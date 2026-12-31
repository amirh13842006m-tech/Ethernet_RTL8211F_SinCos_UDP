--------------------------------------------------------------------------------
-- Module Name : rgmii_tx
-- Description : Generic RGMII v2.0 Transmit Physical Interface using Xilinx
--               7-Series ODDR primitives (SAME_EDGE, SYNC reset).
--               Converts 8-bit GMII-style byte stream into 4-bit DDR RGMII
--               across 1000 Mbps (125 MHz), 100 Mbps (25 MHz), and 10 Mbps (2.5 MHz).
--
--               Clocking for TXDLY strap compatibility (RTL8211F Table 6 & 58):
--                 - If board has TXDLY = 0 (RTL8211F default): connect i_tx_clk_90
--                   to 125 MHz +90 deg output of Vivado Clocking Wizard.
--                 - If board has TXDLY = 1 (internal 2ns delay): connect i_tx_clk_90
--                   to the same 125 MHz 0 deg clock as i_tx_clk.
--
--               Xilinx UG949/UG901 compliant: clock-only sensitivity, Active-High
--               sync reset, zero custom functions, zero booleans.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library unisim;
use unisim.vcomponents.all;

entity rgmii_tx is
    generic (
        G_DEFAULT_SPEED : integer range 0 to 2 := 2 -- Default speed: 0 = 10M, 1 = 100M, 2 = 1000M
    );
    port (
        -- Clocks & Reset (from Clocking Wizard + Block 1)
        i_tx_clk      : in  std_logic;                    -- 125 MHz (0 deg) TX logic & TXD/TXCTL ODDR clock
        i_tx_clk_90   : in  std_logic;                    -- 125 MHz (+90 deg if TXDLY=0, else 0 deg) for TXC ODDR
        i_tx_rst      : in  std_logic;                    -- Active-High synchronous reset in i_tx_clk domain
        i_speed       : in  std_logic_vector(1 downto 0); -- "00"=10M, "01"=100M, "10"=1000M (synchronized internally)

        -- From Block 1 (rgmii_tx_clk_gen)
        i_tx_clk_en   : in  std_logic;                    -- 1-cycle nibble/byte rate strobe from Block 1
        i_txc_ddr_h   : in  std_logic;                    -- TXC ODDR D1 pattern from Block 1
        i_txc_ddr_l   : in  std_logic;                    -- TXC ODDR D2 pattern from Block 1

        -- Upstream MAC Byte Interface (in i_tx_clk domain)
        o_mac_tx_en   : out std_logic;                    -- Byte-rate accept strobe: MAC advances byte when '1'
        i_tx_en       : in  std_logic;                    -- '1' during valid TX Ethernet frame
        i_tx_er       : in  std_logic;                    -- '1' to inject TX error symbol (normally '0')
        i_tx_data     : in  std_logic_vector(7 downto 0); -- 8-bit TX byte from MAC

        -- Physical RGMII TX Pins (directly from Xilinx ODDR primitives)
        o_rgmii_txc   : out std_logic;                    -- RTL8211F Pin 20 (TXC)
        o_rgmii_txctl : out std_logic;                    -- RTL8211F Pin 19 (TXCTL)
        o_rgmii_txd   : out std_logic_vector(3 downto 0)  -- RTL8211F Pins 15..18 (TXD[3:0])
    );
end entity rgmii_tx;

architecture rtl of rgmii_tx is

    constant C_SPEED_10M     : std_logic_vector(1 downto 0) := "00";
    constant C_SPEED_100M    : std_logic_vector(1 downto 0) := "01";
    constant C_SPEED_1000M   : std_logic_vector(1 downto 0) := "10";
    constant C_DEFAULT_SPEED : std_logic_vector(1 downto 0) := std_logic_vector(to_unsigned(G_DEFAULT_SPEED, 2));

    -- 2-FF CDC synchronizer for speed input
    signal r_speed_meta : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;
    signal r_speed_sync : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;

    -- 10/100 Mbps nibble-splitting state
    signal r_nibble_hi  : std_logic := '0';
    signal r_byte_hi    : std_logic_vector(3 downto 0) := (others => '0');
    signal r_tx_en_hold : std_logic := '0';
    signal r_tx_er_hold : std_logic := '0';

    signal r_txc_h_90 : std_logic := '0';
    signal r_txc_l_90 : std_logic := '0';
    -- Registered DDR inputs feeding Xilinx ODDRs (aligned with Block 1 i_txc_ddr_h/l)
    signal r_txd_h      : std_logic_vector(3 downto 0) := (others => '0');
    signal r_txd_l      : std_logic_vector(3 downto 0) := (others => '0');
    signal r_txctl_h    : std_logic := '0';
    signal r_txctl_l    : std_logic := '0';

    signal s_speed_1000m : std_logic;
    signal s_speed_valid : std_logic;

    attribute ASYNC_REG     : string;
    attribute SHREG_EXTRACT : string;
    attribute ASYNC_REG     of r_speed_meta : signal is "TRUE";
    attribute ASYNC_REG     of r_speed_sync : signal is "TRUE";
    attribute SHREG_EXTRACT of r_speed_meta : signal is "NO";
    attribute SHREG_EXTRACT of r_speed_sync : signal is "NO";

begin

    -- Synchronize speed selection into i_tx_clk domain (clock-only sensitivity)
    p_speed_sync : process(i_tx_clk)
    begin
        if rising_edge(i_tx_clk) then
            if i_tx_rst = '1' then
                r_speed_meta <= C_DEFAULT_SPEED;
                r_speed_sync <= C_DEFAULT_SPEED;
            else
                r_speed_meta <= i_speed;
                r_speed_sync <= r_speed_meta;
            end if;
        end if;
    end process p_speed_sync;

    -- Byte-rate acceptance strobe for upstream MAC:
    --   1000M    : active every i_tx_clk_en (125 MHz)
    --   100M/10M : active every 2nd i_tx_clk_en when consuming a new byte (r_nibble_hi = '0')
    s_speed_1000m <= '1' when r_speed_sync = C_SPEED_1000M else '0';
    s_speed_valid <= '1' when r_speed_sync /= "11"         else '0';
    o_mac_tx_en   <= i_tx_clk_en and s_speed_valid and (s_speed_1000m or (not r_nibble_hi));

    -- Prepare DDR TXD and TXCTL nibbles (clock-only sensitivity, Active-High sync reset)
    p_tx_prep : process(i_tx_clk)
    begin
        if rising_edge(i_tx_clk) then
            if i_tx_rst = '1' then
                r_nibble_hi  <= '0';
                r_byte_hi    <= (others => '0');
                r_tx_en_hold <= '0';
                r_tx_er_hold <= '0';
                r_txd_h      <= (others => '0');
                r_txd_l      <= (others => '0');
                r_txctl_h    <= '0';
                r_txctl_l    <= '0';
            elsif i_tx_clk_en = '1' then
                if r_speed_sync = C_SPEED_1000M then
                    -- 1000 Mbps: Low nibble on rising edge, High nibble on falling edge
                    r_nibble_hi <= '0';
                    r_txd_h     <= i_tx_data(3 downto 0);
                    r_txd_l     <= i_tx_data(7 downto 4);
                    r_txctl_h   <= i_tx_en;
                    r_txctl_l   <= i_tx_en xor i_tx_er;

                elsif (r_speed_sync = C_SPEED_100M) or (r_speed_sync = C_SPEED_10M) then
                    -- 10/100 Mbps: Send Low nibble on 1st tick, saved High nibble on 2nd tick
                    if r_nibble_hi = '0' then
                        if i_tx_en = '1' then
                            r_txd_h      <= i_tx_data(3 downto 0);
                            r_txd_l      <= i_tx_data(3 downto 0);
                            r_txctl_h    <= '1';
                            r_txctl_l    <= '1' xor i_tx_er;
                            r_byte_hi    <= i_tx_data(7 downto 4);
                            r_tx_en_hold <= '1';
                            r_tx_er_hold <= i_tx_er;
                            r_nibble_hi  <= '1';
                        else
                            r_txd_h      <= (others => '0');
                            r_txd_l      <= (others => '0');
                            r_txctl_h    <= '0';
                            r_txctl_l    <= i_tx_er; -- '0' xor i_tx_er
                            r_tx_en_hold <= '0';
                            r_tx_er_hold <= '0';
                            r_nibble_hi  <= '0';
                        end if;
                    else
                        -- Transmit stored High nibble of current byte
                        r_txd_h      <= r_byte_hi;
                        r_txd_l      <= r_byte_hi;
                        r_txctl_h    <= r_tx_en_hold;
                        r_txctl_l    <= r_tx_en_hold xor r_tx_er_hold;
                        r_nibble_hi  <= '0';
                    end if;

                else
                    -- Reserved speed ("11"): Safe idle
                    r_nibble_hi <= '0';
                    r_txd_h     <= (others => '0');
                    r_txd_l     <= (others => '0');
                    r_txctl_h   <= '0';
                    r_txctl_l   <= '0';
                end if;
            end if;
        end if;
    end process p_tx_prep;

    p_txc_pipe_90 : process(i_tx_clk_90)
    begin
        if rising_edge(i_tx_clk_90) then
            r_txc_h_90 <= i_txc_ddr_h;
            r_txc_l_90 <= i_txc_ddr_l;
        end if;
    end process p_txc_pipe_90;

    -- Xilinx ODDR for RGMII_TXC (uses i_tx_clk_90 for optional +2 ns skew; R='0' since D1/D2='0' in reset)
    u_oddr_txc : ODDR
        generic map (
            DDR_CLK_EDGE => "SAME_EDGE",
            INIT         => '0',
            SRTYPE       => "SYNC"
        )
        port map (
            Q  => o_rgmii_txc,
            C  => i_tx_clk_90,
            CE => '1',
            D1 => r_txc_h_90,
            D2 => r_txc_l_90,
            R  => '0',
            S  => '0'
        );

    -- Xilinx ODDR for RGMII_TXCTL
    u_oddr_txctl : ODDR
        generic map (
            DDR_CLK_EDGE => "SAME_EDGE",
            INIT         => '0',
            SRTYPE       => "SYNC"
        )
        port map (
            Q  => o_rgmii_txctl,
            C  => i_tx_clk,
            CE => '1',
            D1 => r_txctl_h,
            D2 => r_txctl_l,
            R  => i_tx_rst,
            S  => '0'
        );

    -- Xilinx ODDRs for RGMII_TXD[3:0]
    g_oddr_txd : for i in 0 to 3 generate
        u_oddr_txd : ODDR
            generic map (
                DDR_CLK_EDGE => "SAME_EDGE",
                INIT         => '0',
                SRTYPE       => "SYNC"
            )
            port map (
                Q  => o_rgmii_txd(i),
                C  => i_tx_clk,
                CE => '1',
                D1 => r_txd_h(i),
                D2 => r_txd_l(i),
                R  => i_tx_rst,
                S  => '0'
            );
    end generate g_oddr_txd;

end architecture rtl;