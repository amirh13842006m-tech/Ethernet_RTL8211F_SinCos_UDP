--------------------------------------------------------------------------------
-- Module Name : rgmii_if_top
-- Description : Complete RGMII Physical Interface Block (Block 3) combining
--               BUFG for PHY RXC, rgmii_tx (ODDR), and rgmii_rx (IDDR + optional
--               IDELAYE2/IDELAYCTRL for full RXDLY=0 and RXDLY=1 flexibility).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

library unisim;
use unisim.vcomponents.all;

entity rgmii_if_top is
    generic (
        G_DEFAULT_SPEED     : integer range 0 to 2     := 2;   -- 0=10M, 1=100M, 2=1000M
        G_RX_IDELAY_EN      : integer range 0 to 1     := 0;   -- 0=Bypass IDELAYE2, 1=Enable IDELAYE2
        G_RX_IDELAY_TAPS    : integer range 0 to 31    := 18;  -- Tap value (0..31) when G_RX_IDELAY_EN=1
        G_RXC_INVERT        : integer range 0 to 1     := 0;   -- 0=Normal RXC, 1=Invert RXC at IDDR
        G_IDELAY_REFCLK_MHZ : integer range 190 to 210 := 200; -- IDELAYCTRL refclk freq (MHz)
        G_INST_IDELAYCTRL   : integer range 0 to 1     := 1    -- 1=Instantiate IDELAYCTRL, 0=External
    );
    port (
        -- Clocks, Resets & Speed
        i_tx_clk       : in  std_logic;                    -- 125 MHz (0 deg)
        i_tx_clk_90    : in  std_logic;                    -- 125 MHz (+90 deg if TXDLY=0, else 0 deg)
        i_tx_rst       : in  std_logic;                    -- Active-High sync reset (from Block 1 o_tx_rst)
        o_rx_clk       : out std_logic;                    -- BUFG-buffered RX clock
        i_rx_rst       : in  std_logic;                    -- Active-High sync reset (from Block 1 o_rx_rst)
        i_ref_clk_200m : in  std_logic;                    -- 200 MHz refclk for IDELAYCTRL (tie '0' if G_RX_IDELAY_EN=0)
        i_ref_rst      : in  std_logic;                    -- Active-High reset for IDELAYCTRL (tie '0' if G_RX_IDELAY_EN=0)
        o_idelay_rdy   : out std_logic;                    -- '1' when IDELAYCTRL calibrated
        i_speed        : in  std_logic_vector(1 downto 0); -- From Block 2 o_link_speed

        -- Block 1 TX Clock Generator Signals
        i_tx_clk_en    : in  std_logic;
        i_txc_ddr_h    : in  std_logic;
        i_txc_ddr_l    : in  std_logic;

        -- MAC Byte-Level TX Interface (in i_tx_clk domain)
        o_mac_tx_en    : out std_logic;
        i_mac_tx_en    : in  std_logic;
        i_mac_tx_er    : in  std_logic;
        i_mac_tx_data  : in  std_logic_vector(7 downto 0);

        -- MAC Byte-Level RX Interface (in o_rx_clk domain)
        o_mac_rx_dv    : out std_logic;
        o_mac_rx_en    : out std_logic;
        o_mac_rx_er    : out std_logic;
        o_mac_rx_data  : out std_logic_vector(7 downto 0);

        -- Physical RTL8211F RGMII Pins
        o_rgmii_txc    : out std_logic;
        o_rgmii_txctl  : out std_logic;
        o_rgmii_txd    : out std_logic_vector(3 downto 0);
        i_rgmii_rxc    : in  std_logic;
        i_rgmii_rxctl  : in  std_logic;
        i_rgmii_rxd    : in  std_logic_vector(3 downto 0)
    );
end entity rgmii_if_top;

architecture rtl of rgmii_if_top is

    signal s_rx_clk_bufg : std_logic;

begin

    u_rx_clk_bufg : BUFG
        port map (
            I => i_rgmii_rxc,
            O => s_rx_clk_bufg
        );

    o_rx_clk <= s_rx_clk_bufg;

    u_rgmii_tx : entity work.rgmii_tx
        generic map (
            G_DEFAULT_SPEED => G_DEFAULT_SPEED
        )
        port map (
            i_tx_clk      => i_tx_clk,
            i_tx_clk_90   => i_tx_clk_90,
            i_tx_rst      => i_tx_rst,
            i_speed       => i_speed,
            i_tx_clk_en   => i_tx_clk_en,
            i_txc_ddr_h   => i_txc_ddr_h,
            i_txc_ddr_l   => i_txc_ddr_l,
            o_mac_tx_en   => o_mac_tx_en,
            i_tx_en       => i_mac_tx_en,
            i_tx_er       => i_mac_tx_er,
            i_tx_data     => i_mac_tx_data,
            o_rgmii_txc   => o_rgmii_txc,
            o_rgmii_txctl => o_rgmii_txctl,
            o_rgmii_txd   => o_rgmii_txd
        );

    u_rgmii_rx : entity work.rgmii_rx
        generic map (
            G_DEFAULT_SPEED     => G_DEFAULT_SPEED,
            G_RX_IDELAY_EN      => G_RX_IDELAY_EN,
            G_RX_IDELAY_TAPS    => G_RX_IDELAY_TAPS,
            G_RXC_INVERT        => G_RXC_INVERT,
            G_IDELAY_REFCLK_MHZ => G_IDELAY_REFCLK_MHZ,
            G_INST_IDELAYCTRL   => G_INST_IDELAYCTRL
        )
        port map (
            i_rx_clk       => s_rx_clk_bufg,
            i_rx_rst       => i_rx_rst,
            i_ref_clk_200m => i_ref_clk_200m,
            i_ref_rst      => i_ref_rst,
            o_idelay_rdy   => o_idelay_rdy,
            i_speed        => i_speed,
            i_rgmii_rxctl  => i_rgmii_rxctl,
            i_rgmii_rxd    => i_rgmii_rxd,
            o_rx_dv        => o_mac_rx_dv,
            o_rx_byte_en   => o_mac_rx_en,
            o_rx_er        => o_mac_rx_er,
            o_rx_data      => o_mac_rx_data
        );

end architecture rtl;