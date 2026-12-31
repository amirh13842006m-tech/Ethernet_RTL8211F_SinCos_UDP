--------------------------------------------------------------------------------
-- Module Name : phy_clk_rst_top
-- Description : Top-level Clock & Reset Management Block (Block 1) for
--               RTL8211F / Generic RGMII Ethernet PHY on Xilinx/AMD FPGAs.
--
--               Design highlights (Xilinx UG949 & UG901 compliant):
--                 - Clock-only sensitivity lists in all processes
--                 - Active-High synchronous internal resets (o_sys_rst, o_tx_rst, o_rx_rst)
--                 - Zero custom functions, zero booleans (100% integer/positive generics)
--                 - Zero combinational logic on cross-domain RX reset CDC path
--                 - Directly usable in Vivado Block Design with Clocking Wizard IP
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity phy_clk_rst_top is
    generic (
        G_SYS_CLK_FREQ_HZ : positive              := 100_000_000; -- System clock freq from Clocking Wizard (Hz)
        G_RST_ASSERT_US   : positive              := 15_000;      -- PHY reset assert time (us) (>= 10,000 for RTL8211F)
        G_POST_WAIT_US    : positive              := 35_000;      -- Post-reset settle time (us) (>= 30,000 for RTL8211F)
        G_EXT_RST_ACTIVE  : integer range 0 to 1  := 0;           -- External reset polarity: 0 = Active-Low, 1 = Active-High
        G_PHY_RST_ACTIVE  : integer range 0 to 1  := 0;           -- PHY reset pin polarity:  0 = Active-Low (PHYRSTB), 1 = Active-High
        G_RST_SYNC_STAGES : integer range 2 to 16 := 3;           -- Reset synchronizer FF stages
        G_DEFAULT_SPEED   : integer range 0 to 2  := 2;           -- Default speed: 0 = 10M, 1 = 100M, 2 = 1000M
        G_HEARTBEAT_BITS  : integer range 4 to 28 := 25           -- RXC LED heartbeat divider (~1.8 Hz @ 125 MHz)
    );
    port (
        -- Clocks & External Reset/PLL Lock (connect from Vivado Clocking Wizard)
        i_sys_clk          : in  std_logic; -- System / MDIO clock
        i_tx_clk_125m      : in  std_logic; -- 125 MHz TX clock from Clocking Wizard
        i_rx_clk           : in  std_logic; -- RGMII RXC clock from PHY (Pin 27)
        i_ext_rst          : in  std_logic; -- External reset (polarity set by G_EXT_RST_ACTIVE)
        i_pll_locked       : in  std_logic; -- Clocking Wizard 'locked' output (Active-High)

        -- Control Inputs
        i_phy_reinit_req   : in  std_logic;                    -- Active-High manual/SW PHY reset request
        i_speed            : in  std_logic_vector(1 downto 0); -- Speed: "00"=10M, "01"=100M, "10"=1000M

        -- Synchronized Active-High Reset Outputs (Xilinx UG949 native FDRE/FDSE)
        o_sys_rst          : out std_logic; -- Active-High sync reset for i_sys_clk domain
        o_tx_rst           : out std_logic; -- Active-High sync reset for i_tx_clk_125m domain
        o_rx_rst           : out std_logic; -- Active-High sync reset for i_rx_clk domain (released after PHY ready)

        -- PHY Hardware Control & Status
        o_phy_rst          : out std_logic; -- Connect directly to RTL8211F PHYRSTB (Pin 12)
        o_phy_ready        : out std_logic; -- '1' when PHY is ready for MDIO register access

        -- RGMII TX Clock Outputs
        o_tx_clk_en        : out std_logic; -- 1-cycle clock enable for TX MAC logic (in 125 MHz domain)
        o_txc_ddr_h        : out std_logic; -- Feed to Xilinx ODDR D1 for RGMII_TXC
        o_txc_ddr_l        : out std_logic; -- Feed to Xilinx ODDR D2 for RGMII_TXC

        -- Hardware Bring-Up Debug Output
        o_rx_clk_heartbeat : out std_logic  -- Connect to board LED to verify PHY RXC activity
    );
end entity phy_clk_rst_top;

architecture rtl of phy_clk_rst_top is

    constant C_EXT_RST_VEC : unsigned(0 downto 0) := to_unsigned(G_EXT_RST_ACTIVE, 1);
    constant C_EXT_RST_ACT : std_logic := C_EXT_RST_VEC(0);

    signal s_ext_rst       : std_logic;
    signal s_sys_rst_in    : std_logic;
    signal s_tx_rst_in     : std_logic;

    signal s_sys_rst       : std_logic;
    signal s_tx_rst        : std_logic;
    signal s_rx_rst        : std_logic;

    signal s_phy_ready     : std_logic;

    -- 2-FF synchronizer for manual/SW re-init request (safe for external pushbuttons)
    signal r_reinit_meta   : std_logic := '0';
    signal r_reinit_sync   : std_logic := '0';

    -- Heartbeat counter in i_rx_clk domain
    signal r_rx_hb_cnt     : unsigned(G_HEARTBEAT_BITS - 1 downto 0) := (others => '0');

    attribute ASYNC_REG     : string;
    attribute SHREG_EXTRACT : string;
    attribute ASYNC_REG     of r_reinit_meta : signal is "TRUE";
    attribute ASYNC_REG     of r_reinit_sync : signal is "TRUE";
    attribute SHREG_EXTRACT of r_reinit_meta : signal is "NO";
    attribute SHREG_EXTRACT of r_reinit_sync : signal is "NO";

begin 

    -- Normalize external reset to Active-High:
    --   G_EXT_RST_ACTIVE = 0 (Active-Low)  -> s_ext_rst = not i_ext_rst
    --   G_EXT_RST_ACTIVE = 1 (Active-High) -> s_ext_rst = i_ext_rst
    s_ext_rst    <= not (i_ext_rst xor C_EXT_RST_ACT);

    -- Active-High combined reset request when external reset is active OR PLL is unlocked
    s_sys_rst_in <= s_ext_rst or (not i_pll_locked);
    s_tx_rst_in  <= s_ext_rst or (not i_pll_locked);

    -- 1) System clock domain synchronous reset synchronizer
    u_sys_rst_sync : entity work.rst_sync
        generic map (
            G_STAGES         => G_RST_SYNC_STAGES,
            G_IN_RST_ACTIVE  => 1,
            G_OUT_RST_ACTIVE => 1
        )
        port map (
            i_clk    => i_sys_clk,
            i_rst_in => s_sys_rst_in,
            o_rst    => s_sys_rst
        );

    -- 2) TX 125 MHz clock domain synchronous reset synchronizer
    u_tx_rst_sync : entity work.rst_sync
        generic map (
            G_STAGES         => G_RST_SYNC_STAGES,
            G_IN_RST_ACTIVE  => 1,
            G_OUT_RST_ACTIVE => 1
        )
        port map (
            i_clk    => i_tx_clk_125m,
            i_rst_in => s_tx_rst_in,
            o_rst    => s_tx_rst
        );

    -- 3) RX clock domain synchronous reset synchronizer
    --    Fed directly from registered FF s_phy_ready (zero combinational CDC logic!).
    --    When s_phy_ready = '0' (reset, PLL unlock, or PHY settling), o_rx_rst = '1'.
    u_rx_rst_sync : entity work.rst_sync
        generic map (
            G_STAGES         => G_RST_SYNC_STAGES,
            G_IN_RST_ACTIVE  => 0,
            G_OUT_RST_ACTIVE => 1
        )
        port map (
            i_clk    => i_rx_clk,
            i_rst_in => s_phy_ready,
            o_rst    => s_rx_rst
        );

    -- Synchronize manual/SW PHY re-init request into i_sys_clk domain (clock-only sensitivity list)
    p_reinit_sync : process(i_sys_clk)
    begin
        if rising_edge(i_sys_clk) then
            if s_sys_rst = '1' then
                r_reinit_meta <= '0';
                r_reinit_sync <= '0';
            else
                r_reinit_meta <= i_phy_reinit_req;
                r_reinit_sync <= r_reinit_meta;
            end if;
        end if;
    end process p_reinit_sync;
 
    -- 4) PHY Hardware Reset Sequencer
    u_phy_reset_ctrl : entity work.phy_reset_ctrl
        generic map (
            G_CLK_FREQ_HZ    => G_SYS_CLK_FREQ_HZ,
            G_RST_ASSERT_US  => G_RST_ASSERT_US,
            G_POST_WAIT_US   => G_POST_WAIT_US,
            G_PHY_RST_ACTIVE => G_PHY_RST_ACTIVE
        )
        port map (
            i_clk        => i_sys_clk,
            i_sys_rst    => s_sys_rst,
            i_reinit_req => r_reinit_sync,
            o_phy_rst    => o_phy_rst,
            o_phy_ready  => s_phy_ready
        );

    -- 5) Multi-Speed RGMII TX Clock Enable & DDR Pattern Generator
    u_rgmii_tx_clk_gen : entity work.rgmii_tx_clk_gen
        generic map (
            G_DEFAULT_SPEED => G_DEFAULT_SPEED
        )
        port map (
            i_tx_clk_125m => i_tx_clk_125m,
            i_tx_rst      => s_tx_rst,
            i_speed       => i_speed,
            o_tx_clk_en   => o_tx_clk_en,
            o_txc_ddr_h   => o_txc_ddr_h,
            o_txc_ddr_l   => o_txc_ddr_l
        );

    -- 6) RX Clock Heartbeat Counter (clock-only sensitivity list)
    p_rx_hb : process(i_rx_clk)
    begin
        if rising_edge(i_rx_clk) then
            if s_rx_rst = '1' then
                r_rx_hb_cnt <= (others => '0');
            else
                r_rx_hb_cnt <= r_rx_hb_cnt + 1;
            end if;
        end if;
    end process p_rx_hb;

    -- Output assignments
    o_sys_rst          <= s_sys_rst;
    o_tx_rst           <= s_tx_rst;
    o_rx_rst           <= s_rx_rst;
    o_phy_ready        <= s_phy_ready;
    o_rx_clk_heartbeat <= std_logic(r_rx_hb_cnt(G_HEARTBEAT_BITS - 1));

end architecture rtl;