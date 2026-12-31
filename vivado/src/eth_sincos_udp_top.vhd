--------------------------------------------------------------------------------
-- Module Name : eth_sincos_udp_top
-- Description : Complete Hardware Top-Level instantiating:
--                 1) clk_wiz_0         (Vivado Clocking Wizard IP: 50M -> 100M/125M/125M90/200M)
--                 2) rtl8211f_udp_core (Verified RTL8211F RGMII + MAC + ARP/Ping + UDP Core)
--                 3) eth_sincos_udp_app(5-Byte Command Parser + Q1.15 Sin/Cos DDS Packetizer)
--
--               Matches board pinout in xc7z020_rtl8211f_sincos.xdc (Zynq-7020 / RTL8211F):
--                 - Default FPGA IP   : 192.168.1.50
--                 - Default FPGA MAC  : 02:00:00:11:22:33
--                 - Default UDP Port  : 5000
--                 - Default K         : 100 samples/packet (608-byte UDP payload)
--                 - Default Rate      : 50 packets/sec (5,000 samples/sec)
--
--               Xilinx UG949/UG901 compliant: ZERO variables, ZERO custom functions,
--               ZERO booleans, 100% integer/positive generics.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eth_sincos_udp_top is
    generic (
        -- System & RTL8211F PHY Configuration
        G_SYS_CLK_FREQ_HZ : positive                 := 100_000_000;
        G_EXT_RST_ACTIVE  : integer range 0 to 1     := 0;
        G_PHY_ADDR        : integer range 0 to 31    := 0;

        -- Verified Board RGMII RX IDELAY Settings
        G_RX_IDELAY_EN    : integer range 0 to 1     := 1;
        G_RX_IDELAY_TAPS  : integer range 0 to 31    := 18;
        G_RXC_INVERT      : integer range 0 to 1     := 0;
        G_INST_IDELAYCTRL : integer range 0 to 1     := 1;

        -- FPGA Network Identity (Default: 02:00:00:11:22:33 / 192.168.1.50)
        G_FPGA_MAC_B0     : integer range 0 to 255   := 16#02#;
        G_FPGA_MAC_B1     : integer range 0 to 255   := 16#00#;
        G_FPGA_MAC_B2     : integer range 0 to 255   := 16#00#;
        G_FPGA_MAC_B3     : integer range 0 to 255   := 16#11#;
        G_FPGA_MAC_B4     : integer range 0 to 255   := 16#22#;
        G_FPGA_MAC_B5     : integer range 0 to 255   := 16#33#;

        G_FPGA_IP_B0      : integer range 0 to 255   := 192;
        G_FPGA_IP_B1      : integer range 0 to 255   := 168;
        G_FPGA_IP_B2      : integer range 0 to 255   := 1;
        G_FPGA_IP_B3      : integer range 0 to 255   := 50;

        -- UDP Port & Waveform Streaming Parameters
        G_UDP_PORT        : integer range 1 to 65535 := 5000;      -- Target / FPGA UDP Port
        G_USE_FIXED_PORT  : integer range 0 to 1     := 0;         -- 0=Reply to GUI Local Bind Port automatically
        G_FIXED_DST_PORT  : integer range 1 to 65535 := 5001;      -- Used only if G_USE_FIXED_PORT = 1
        G_SAMPLES_PER_PKT : integer range 1 to 244   := 100;       -- K samples per packet (payload = 8 + 6*K)
        G_PKT_PERIOD_CLKS : positive                 := 2_500_000; -- 20 ms @ 125 MHz = 50 pkt/s (5000 samples/s)

        -- Configurable Mid/End Markers (Little-Endian defaults: 0xABCD -> CD AB, 0xCDEF -> EF CD)
        G_MID_MARKER_B0   : integer range 0 to 255   := 16#CD#;
        G_MID_MARKER_B1   : integer range 0 to 255   := 16#AB#;
        G_END_MARKER_B0   : integer range 0 to 255   := 16#EF#;
        G_END_MARKER_B1   : integer range 0 to 255   := 16#CD#
    );
    port (
        -- 50 MHz Board Input Clock (Pin U18)
        i_sys_clk     : in    std_logic;

        -- Physical RTL8211F RGMII & MDIO Pins (matching xc7z020_rtl8211f_sincos.xdc)
        o_phy_mdc     : out   std_logic;
        io_phy_mdio   : inout std_logic;
        o_rgmii_txc   : out   std_logic;
        o_rgmii_txctl : out   std_logic;
        o_rgmii_txd   : out   std_logic_vector(3 downto 0);
        i_rgmii_rxc   : in    std_logic;
        i_rgmii_rxctl : in    std_logic;
        i_rgmii_rxd   : in    std_logic_vector(3 downto 0);

        -- Diagnostic Board LEDs (matching xc7z020_rtl8211f_sincos.xdc)
        o_led_udp_rx  : out   std_logic; -- Toggles on every valid 5-byte GUI command received
        o_led_udp_tx  : out   std_logic  -- Toggles on every framed Sin/Cos UDP packet sent
    );
end entity eth_sincos_udp_top;

architecture rtl of eth_sincos_udp_top is

    -- Vivado Clocking Wizard IP Component (already in sources_1/ip/clk_wiz_0)
    component clk_wiz_0
        port (
            sys_clk        : out std_logic;
            tx_clk_125m    : out std_logic;
            tx_clk_125m_90 : out std_logic;
            ref_clk_200m   : out std_logic;
            locked         : out std_logic;
            clk_in1        : in  std_logic
        );
    end component;

    -- Clocks & Resets
    signal s_sys_clk        : std_logic;
    signal s_tx_clk_125m    : std_logic;
    signal s_tx_clk_125m_90 : std_logic;
    signal s_ref_clk_200m   : std_logic;
    signal s_pll_locked     : std_logic;
    signal s_user_rst       : std_logic;

    -- Decoupled User UDP RX Bus (125 MHz domain)
    signal s_udp_rx_tdata   : std_logic_vector(7 downto 0);
    signal s_udp_rx_tvalid  : std_logic;
    signal s_udp_rx_tlast   : std_logic;
    signal s_rx_src_mac     : std_logic_vector(47 downto 0);
    signal s_rx_src_ip      : std_logic_vector(31 downto 0);
    signal s_rx_src_port    : std_logic_vector(15 downto 0);

    -- Decoupled User UDP TX Bus (125 MHz domain)
    signal s_tx_dst_mac     : std_logic_vector(47 downto 0);
    signal s_tx_dst_ip      : std_logic_vector(31 downto 0);
    signal s_tx_src_port    : std_logic_vector(15 downto 0);
    signal s_tx_dst_port    : std_logic_vector(15 downto 0);
    signal s_tx_pay_len     : std_logic_vector(15 downto 0);
    signal s_udp_tx_tdata   : std_logic_vector(7 downto 0);
    signal s_udp_tx_tvalid  : std_logic;
    signal s_udp_tx_tlast   : std_logic;
    signal s_udp_tx_tready  : std_logic;
    signal s_udp_tx_done    : std_logic;

    -- Diagnostic LED Toggles
    signal s_cmd_valid      : std_logic;
    signal r_led_rx_tog     : std_logic := '0';
    signal r_led_tx_tog     : std_logic := '0';

begin

    ----------------------------------------------------------------------------
    -- 1. Vivado Clocking Wizard IP Core
    ----------------------------------------------------------------------------
    u_clk_wiz : clk_wiz_0
        port map (
            clk_in1        => i_sys_clk,
            sys_clk        => s_sys_clk,
            tx_clk_125m    => s_tx_clk_125m,
            tx_clk_125m_90 => s_tx_clk_125m_90,
            ref_clk_200m   => s_ref_clk_200m,
            locked         => s_pll_locked
        );

    ----------------------------------------------------------------------------
    -- 2. Verified RTL8211F Ethernet + ARP + Ping + UDP Core
    ----------------------------------------------------------------------------
    u_udp_core : entity work.rtl8211f_udp_core
        generic map (
            G_SYS_CLK_FREQ_HZ => G_SYS_CLK_FREQ_HZ,
            G_EXT_RST_ACTIVE  => G_EXT_RST_ACTIVE,
            G_PHY_ADDR        => G_PHY_ADDR,
            G_RX_IDELAY_EN    => G_RX_IDELAY_EN,
            G_RX_IDELAY_TAPS  => G_RX_IDELAY_TAPS,
            G_RXC_INVERT      => G_RXC_INVERT,
            G_INST_IDELAYCTRL => G_INST_IDELAYCTRL,
            G_RX_FIFO_ADDR_W  => 13,
            G_FPGA_MAC_B0     => G_FPGA_MAC_B0,
            G_FPGA_MAC_B1     => G_FPGA_MAC_B1,
            G_FPGA_MAC_B2     => G_FPGA_MAC_B2,
            G_FPGA_MAC_B3     => G_FPGA_MAC_B3,
            G_FPGA_MAC_B4     => G_FPGA_MAC_B4,
            G_FPGA_MAC_B5     => G_FPGA_MAC_B5,
            G_FPGA_IP_B0      => G_FPGA_IP_B0,
            G_FPGA_IP_B1      => G_FPGA_IP_B1,
            G_FPGA_IP_B2      => G_FPGA_IP_B2,
            G_FPGA_IP_B3      => G_FPGA_IP_B3,
            G_UDP_RX_PORT     => G_UDP_PORT,
            G_UDP_ALLOW_BCAST => 1
        )
        port map (
            -- Clocks & Reset (i_ext_rst tied inactive '1' since G_EXT_RST_ACTIVE = 0)
            i_sys_clk        => s_sys_clk,
            i_tx_clk_125m    => s_tx_clk_125m,
            i_tx_clk_125m_90 => s_tx_clk_125m_90,
            i_ref_clk_200m   => s_ref_clk_200m,
            i_pll_locked     => s_pll_locked,
            i_ext_rst        => '1',
            i_phy_reinit_req => '0',
            o_sys_rst        => open,
            o_user_rst       => s_user_rst,

            -- User UDP RX Interface
            m_udp_rx_tdata   => s_udp_rx_tdata,
            m_udp_rx_tvalid  => s_udp_rx_tvalid,
            m_udp_rx_tlast   => s_udp_rx_tlast,
            o_rx_src_mac     => s_rx_src_mac,
            o_rx_src_ip      => s_rx_src_ip,
            o_rx_src_port    => s_rx_src_port,
            o_rx_pay_len     => open,
            o_udp_rx_done    => open,

            -- User UDP TX Interface
            i_tx_dst_mac     => s_tx_dst_mac,
            i_tx_dst_ip      => s_tx_dst_ip,
            i_tx_src_port    => s_tx_src_port,
            i_tx_dst_port    => s_tx_dst_port,
            i_tx_pay_len     => s_tx_pay_len,
            s_udp_tx_tdata   => s_udp_tx_tdata,
            s_udp_tx_tvalid  => s_udp_tx_tvalid,
            s_udp_tx_tlast   => s_udp_tx_tlast,
            s_udp_tx_tready  => s_udp_tx_tready,
            o_udp_tx_done    => s_udp_tx_done,

            -- Unused Manual MDIO Port
            i_mdio_usr_req   => '0',
            i_mdio_usr_wr    => '0',
            i_mdio_usr_reg   => (others => '0'),
            i_mdio_usr_wdata => (others => '0'),
            o_mdio_usr_rdata => open,
            o_mdio_usr_busy  => open,
            o_mdio_usr_done  => open,
            o_mdio_usr_err   => open,

            -- Status & Diagnostics
            o_phy_id_ok      => open,
            o_link_up        => open,
            o_link_duplex    => open,
            o_link_speed     => open,
            o_arp_reply      => open,
            o_ping_reply     => open,
            o_tx_underrun    => open,
            o_rx_clk_dbg     => open,
            o_rx_pkt_good    => open,
            o_rx_pkt_bad     => open,
            o_rx_fifo_ovf    => open,

            -- Physical RTL8211F Pins
            o_phy_rst_n      => open,
            o_phy_mdc        => o_phy_mdc,
            io_phy_mdio      => io_phy_mdio,
            o_rgmii_txc      => o_rgmii_txc,
            o_rgmii_txctl    => o_rgmii_txctl,
            o_rgmii_txd      => o_rgmii_txd,
            i_rgmii_rxc      => i_rgmii_rxc,
            i_rgmii_rxctl    => i_rgmii_rxctl,
            i_rgmii_rxd      => i_rgmii_rxd
        );

    ----------------------------------------------------------------------------
    -- 3. Sin/Cos DDS UDP Application Layer (Command Parser + Framed TX Engine)
    ----------------------------------------------------------------------------
    u_sincos_app : entity work.eth_sincos_udp_app
        generic map (
            G_SAMPLES_PER_PKT => G_SAMPLES_PER_PKT,
            G_PKT_PERIOD_CLKS => G_PKT_PERIOD_CLKS,
            G_MID_MARKER_B0   => G_MID_MARKER_B0,
            G_MID_MARKER_B1   => G_MID_MARKER_B1,
            G_END_MARKER_B0   => G_END_MARKER_B0,
            G_END_MARKER_B1   => G_END_MARKER_B1,
            G_UDP_SRC_PORT    => G_UDP_PORT,
            G_USE_FIXED_PORT  => G_USE_FIXED_PORT,
            G_FIXED_DST_PORT  => G_FIXED_DST_PORT
        )
        port map (
            i_clk           => s_tx_clk_125m,
            i_rst           => s_user_rst,
            s_udp_rx_tdata  => s_udp_rx_tdata,
            s_udp_rx_tvalid => s_udp_rx_tvalid,
            s_udp_rx_tlast  => s_udp_rx_tlast,
            i_rx_src_mac    => s_rx_src_mac,
            i_rx_src_ip     => s_rx_src_ip,
            i_rx_src_port   => s_rx_src_port,
            o_tx_dst_mac    => s_tx_dst_mac,
            o_tx_dst_ip     => s_tx_dst_ip,
            o_tx_src_port   => s_tx_src_port,
            o_tx_dst_port   => s_tx_dst_port,
            o_tx_pay_len    => s_tx_pay_len,
            m_udp_tx_tdata  => s_udp_tx_tdata,
            m_udp_tx_tvalid => s_udp_tx_tvalid,
            m_udp_tx_tlast  => s_udp_tx_tlast,
            m_udp_tx_tready => s_udp_tx_tready,
            i_udp_tx_done   => s_udp_tx_done,
            o_run_en        => open,
            o_freq_step     => open,
            o_cmd_valid     => s_cmd_valid,
            o_cmd_err       => open
        );

    ----------------------------------------------------------------------------
    -- 4. Diagnostic LED Toggles
    ----------------------------------------------------------------------------
    p_leds : process(s_tx_clk_125m)
    begin
        if rising_edge(s_tx_clk_125m) then
            if s_user_rst = '1' then
                r_led_rx_tog <= '0';
                r_led_tx_tog <= '0';
            else
                if s_cmd_valid = '1' then
                    r_led_rx_tog <= not r_led_rx_tog;
                end if;
                if s_udp_tx_done = '1' then
                    r_led_tx_tog <= not r_led_tx_tog;
                end if;
            end if;
        end if;
    end process p_leds;

    o_led_udp_rx <= r_led_rx_tog;
    o_led_udp_tx <= r_led_tx_tog;

end architecture rtl;
