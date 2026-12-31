--------------------------------------------------------------------------------
-- Module Name : rgmii_rx
-- Description : Generic RGMII v2.0 Receive Physical Interface using Xilinx
--               7-Series IDDR (SAME_EDGE_PIPELINED) and optional IDELAYE2 +
--               IDELAYCTRL for full RXDLY=0 (edge-aligned) and RXDLY=1
--               (center-aligned) board compatibility.
--
--               Delay Tuning Generics (all pure integers for Vivado Block Design):
--                 - G_RX_IDELAY_EN      : 0 = Bypass IDELAYE2, 1 = Enable IDELAYE2
--                 - G_RX_IDELAY_TAPS    : 0..31 taps (~78.125 ps/tap @ 200 MHz + ~600 ps base)
--                 - G_RXC_INVERT        : 0 = Normal RXC, 1 = Invert RXC at IDDR (free IOB inverter)
--                 - G_IDELAY_REFCLK_MHZ : 190..210 MHz (default 200 MHz from Clocking Wizard)
--                 - G_INST_IDELAYCTRL   : 1 = Instantiate IDELAYCTRL here, 0 = External IDELAYCTRL
--
--               Xilinx UG949/UG901 compliant: clock-only sensitivity, Active-High
--               sync reset, zero custom functions, zero booleans.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library unisim;
use unisim.vcomponents.all;

entity rgmii_rx is
    generic (
        G_DEFAULT_SPEED     : integer range 0 to 2     := 2;   -- Default speed: 0=10M, 1=100M, 2=1000M
        G_RX_IDELAY_EN      : integer range 0 to 1     := 0;   -- 0=Bypass IDELAYE2 (RXDLY=1), 1=Enable IDELAYE2
        G_RX_IDELAY_TAPS    : integer range 0 to 31    := 18;  -- Tap value (~2.0 ns total @ 200 MHz when 18)
        G_RXC_INVERT        : integer range 0 to 1     := 0;   -- 0=Normal RXC, 1=Invert RXC at IDDR (for edge-aligned RXDLY=0)
        G_IDELAY_REFCLK_MHZ : integer range 190 to 210 := 200; -- Reference clock freq for IDELAYCTRL (MHz)
        G_INST_IDELAYCTRL   : integer range 0 to 1     := 1    -- 1=Instantiate IDELAYCTRL inside, 0=External
    );
    port (
        -- Clocks & Resets
        i_rx_clk       : in  std_logic;                    -- BUFG-buffered PHY RXC (125 / 25 / 2.5 MHz)
        i_rx_rst       : in  std_logic;                    -- Active-High sync reset in i_rx_clk domain
        i_ref_clk_200m : in  std_logic;                    -- 200 MHz ref clock for IDELAYCTRL (tie '0' if G_RX_IDELAY_EN=0)
        i_ref_rst      : in  std_logic;                    -- Active-High reset for IDELAYCTRL (min 52 ns pulse; tie '0' if unused)
        o_idelay_rdy   : out std_logic;                    -- '1' when IDELAYCTRL is calibrated (or '1' if bypassed)

        i_speed        : in  std_logic_vector(1 downto 0); -- "00"=10M, "01"=100M, "10"=1000M (synchronized internally)

        -- Physical RGMII RX Pins (must connect directly from top-level ports when G_RX_IDELAY_EN = 1)
        i_rgmii_rxctl  : in  std_logic;                    -- RTL8211F Pin 26 (RXCTL)
        i_rgmii_rxd    : in  std_logic_vector(3 downto 0); -- RTL8211F Pins 22..25 (RXD[3:0])

        -- Downstream MAC Byte Interface (in i_rx_clk domain)
        o_rx_dv        : out std_logic;                    -- '1' continuously during valid received frame
        o_rx_byte_en   : out std_logic;                    -- '1' on cycles with a new complete 8-bit byte
        o_rx_er        : out std_logic;                    -- '1' if PHY signaled RX error on current byte
        o_rx_data      : out std_logic_vector(7 downto 0)  -- Reassembled 8-bit RX byte
    );
end entity rgmii_rx;

architecture rtl of rgmii_rx is

    constant C_SPEED_10M     : std_logic_vector(1 downto 0) := "00";
    constant C_SPEED_100M    : std_logic_vector(1 downto 0) := "01";
    constant C_SPEED_1000M   : std_logic_vector(1 downto 0) := "10";
    constant C_DEFAULT_SPEED : std_logic_vector(1 downto 0) := std_logic_vector(to_unsigned(G_DEFAULT_SPEED, 2));

    -- Optional IDELAYE2 outputs feeding IDDR
    signal s_rxctl_to_iddr   : std_logic;
    signal s_rxd_to_iddr     : std_logic_vector(3 downto 0);
    signal s_iddr_clk        : std_logic;

    -- 2-FF CDC synchronizer for speed input
    signal r_speed_meta      : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;
    signal r_speed_sync      : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;

    -- Aligned IDDR outputs (Q1 = rising edge nibble, Q2 = falling edge nibble of SAME cycle)
    signal s_rxctl_q1        : std_logic;
    signal s_rxctl_q2        : std_logic;
    signal s_rxd_q1          : std_logic_vector(3 downto 0);
    signal s_rxd_q2          : std_logic_vector(3 downto 0);
    signal s_rx_er_raw       : std_logic;

    -- 10/100 Mbps nibble-to-byte assembler
    signal r_nibble_hi       : std_logic := '0';
    signal r_low_nibble      : std_logic_vector(3 downto 0) := (others => '0');
    signal r_low_er          : std_logic := '0';

    -- Registered outputs
    signal r_rx_dv           : std_logic := '0';
    signal r_rx_byte_en      : std_logic := '0';
    signal r_rx_er           : std_logic := '0';
    signal r_rx_data         : std_logic_vector(7 downto 0) := (others => '0');

    attribute IODELAY_GROUP  : string;
    attribute ASYNC_REG      : string;
    attribute SHREG_EXTRACT  : string;
    attribute ASYNC_REG      of r_speed_meta : signal is "TRUE";
    attribute ASYNC_REG      of r_speed_sync : signal is "TRUE";
    attribute SHREG_EXTRACT  of r_speed_meta : signal is "NO";
    attribute SHREG_EXTRACT  of r_speed_sync : signal is "NO";

begin

    ----------------------------------------------------------------------------
    -- Optional Xilinx IDELAYE2 + IDELAYCTRL on RXD[3:0] & RXCTL
    ----------------------------------------------------------------------------
    g_idelay_bypass : if G_RX_IDELAY_EN = 0 generate
        s_rxctl_to_iddr <= i_rgmii_rxctl;
        s_rxd_to_iddr   <= i_rgmii_rxd;
        o_idelay_rdy    <= '1';
    end generate g_idelay_bypass;

    g_idelay_enable : if G_RX_IDELAY_EN = 1 generate
        attribute IODELAY_GROUP of u_idelay_rxctl : label is "RGMII_RX_IDELAY_GRP";
    begin
        g_ctrl_inst : if G_INST_IDELAYCTRL = 1 generate
            attribute IODELAY_GROUP of u_idelayctrl : label is "RGMII_RX_IDELAY_GRP";
        begin
            u_idelayctrl : IDELAYCTRL
                port map (
                    RDY    => o_idelay_rdy,
                    REFCLK => i_ref_clk_200m,
                    RST    => i_ref_rst
                );
        end generate g_ctrl_inst;

        g_ctrl_ext : if G_INST_IDELAYCTRL = 0 generate
            o_idelay_rdy <= '1';
        end generate g_ctrl_ext;

        -- Fixed tap delay on RGMII_RXCTL
        u_idelay_rxctl : IDELAYE2
            generic map (
                CINVCTRL_SEL          => "FALSE",
                DELAY_SRC             => "IDATAIN",
                HIGH_PERFORMANCE_MODE => "TRUE",
                IDELAY_TYPE           => "FIXED",
                IDELAY_VALUE          => G_RX_IDELAY_TAPS,
                PIPE_SEL              => "FALSE",
                REFCLK_FREQUENCY      => real(G_IDELAY_REFCLK_MHZ),
                SIGNAL_PATTERN        => "DATA"
            )
            port map (
                CNTVALUEOUT => open,
                DATAOUT     => s_rxctl_to_iddr,
                C           => '0',
                CE          => '0',
                CINVCTRL    => '0',
                CNTVALUEIN  => "00000",
                DATAIN      => '0',
                IDATAIN     => i_rgmii_rxctl,
                INC         => '0',
                LD          => '0',
                LDPIPEEN    => '0',
                REGRST      => '0'
            );

        -- Fixed tap delay on RGMII_RXD[3:0]
        g_idelay_rxd : for i in 0 to 3 generate
            attribute IODELAY_GROUP of u_idelay_rxd : label is "RGMII_RX_IDELAY_GRP";
        begin
            u_idelay_rxd : IDELAYE2
                generic map (
                    CINVCTRL_SEL          => "FALSE",
                    DELAY_SRC             => "IDATAIN",
                    HIGH_PERFORMANCE_MODE => "TRUE",
                    IDELAY_TYPE           => "FIXED",
                    IDELAY_VALUE          => G_RX_IDELAY_TAPS,
                    PIPE_SEL              => "FALSE",
                    REFCLK_FREQUENCY      => real(G_IDELAY_REFCLK_MHZ),
                    SIGNAL_PATTERN        => "DATA"
                )
                port map (
                    CNTVALUEOUT => open,
                    DATAOUT     => s_rxd_to_iddr(i),
                    C           => '0',
                    CE          => '0',
                    CINVCTRL    => '0',
                    CNTVALUEIN  => "00000",
                    DATAIN      => '0',
                    IDATAIN     => i_rgmii_rxd(i),
                    INC         => '0',
                    LD          => '0',
                    LDPIPEEN    => '0',
                    REGRST      => '0'
                );
        end generate g_idelay_rxd;
    end generate g_idelay_enable;

    ----------------------------------------------------------------------------
    -- Xilinx IDDR Capture (SAME_EDGE_PIPELINED)
    -- When G_RXC_INVERT = 1, Vivado absorbs clock inversion into IDDR local pin
    ----------------------------------------------------------------------------
    g_rxc_norm : if G_RXC_INVERT = 0 generate
        s_iddr_clk <= i_rx_clk;
    end generate g_rxc_norm;

    g_rxc_inv : if G_RXC_INVERT = 1 generate
        s_iddr_clk <= not i_rx_clk;
    end generate g_rxc_inv;

    u_iddr_rxctl : IDDR
        generic map (
            DDR_CLK_EDGE => "SAME_EDGE_PIPELINED",
            INIT_Q1      => '0',
            INIT_Q2      => '0',
            SRTYPE       => "SYNC"
        )
        port map (
            Q1 => s_rxctl_q1,
            Q2 => s_rxctl_q2,
            C  => s_iddr_clk,
            CE => '1',
            D  => s_rxctl_to_iddr,
            R  => i_rx_rst,
            S  => '0'
        );

    g_iddr_rxd : for i in 0 to 3 generate
        u_iddr_rxd : IDDR
            generic map (
                DDR_CLK_EDGE => "SAME_EDGE_PIPELINED",
                INIT_Q1      => '0',
                INIT_Q2      => '0',
                SRTYPE       => "SYNC"
            )
            port map (
                Q1 => s_rxd_q1(i),
                Q2 => s_rxd_q2(i),
                C  => s_iddr_clk,
                CE => '1',
                D  => s_rxd_to_iddr(i),
                R  => i_rx_rst,
                S  => '0'
            );
    end generate g_iddr_rxd;

    -- RGMII v2.0 RX_ER decoding: Q1 = RX_DV, Q2 = RX_DV xor RX_ER -> RX_ER = Q1 xor Q2
    s_rx_er_raw <= s_rxctl_q1 xor s_rxctl_q2;

    -- Synchronize speed selection into i_rx_clk domain (clock-only sensitivity)
    p_speed_sync : process(i_rx_clk)
    begin
        if rising_edge(i_rx_clk) then
            if i_rx_rst = '1' then
                r_speed_meta <= C_DEFAULT_SPEED;
                r_speed_sync <= C_DEFAULT_SPEED;
            else
                r_speed_meta <= i_speed;
                r_speed_sync <= r_speed_meta;
            end if;
        end if;
    end process p_speed_sync;

    -- Assemble 8-bit bytes across 1000M / 100M / 10M (clock-only sensitivity)
    p_rx_assemble : process(i_rx_clk)
    begin
        if rising_edge(i_rx_clk) then
            if i_rx_rst = '1' then
                r_nibble_hi  <= '0';
                r_low_nibble <= (others => '0');
                r_low_er     <= '0';
                r_rx_dv      <= '0';
                r_rx_byte_en <= '0';
                r_rx_er      <= '0';
                r_rx_data    <= (others => '0');
            else
                if r_speed_sync = C_SPEED_1000M then
                    r_nibble_hi  <= '0';
                    r_rx_dv      <= s_rxctl_q1;
                    r_rx_byte_en <= s_rxctl_q1;
                    r_rx_er      <= s_rx_er_raw;
                    r_rx_data    <= s_rxd_q2 & s_rxd_q1;

                elsif (r_speed_sync = C_SPEED_100M) or (r_speed_sync = C_SPEED_10M) then
                    if s_rxctl_q1 = '1' then
                        if r_nibble_hi = '0' then
                            r_low_nibble <= s_rxd_q1;
                            r_low_er     <= s_rx_er_raw;
                            r_nibble_hi  <= '1';
                            r_rx_byte_en <= '0';
                        else
                            r_rx_data    <= s_rxd_q1 & r_low_nibble;
                            r_rx_dv      <= '1';
                            r_rx_byte_en <= '1';
                            r_rx_er      <= r_low_er or s_rx_er_raw;
                            r_nibble_hi  <= '0';
                        end if;
                    else
                        r_nibble_hi  <= '0';
                        r_rx_dv      <= '0';
                        r_rx_byte_en <= '0';
                        r_rx_er      <= s_rx_er_raw;
                        r_rx_data    <= (others => '0');
                    end if;

                else
                    r_nibble_hi  <= '0';
                    r_rx_dv      <= '0';
                    r_rx_byte_en <= '0';
                    r_rx_er      <= '0';
                    r_rx_data    <= (others => '0');
                end if;
            end if;
        end if;
    end process p_rx_assemble;

    o_rx_dv      <= r_rx_dv;
    o_rx_byte_en <= r_rx_byte_en;
    o_rx_er      <= r_rx_er;
    o_rx_data    <= r_rx_data;

end architecture rtl;