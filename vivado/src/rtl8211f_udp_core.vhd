--------------------------------------------------------------------------------
-- Module Name : rtl8211f_udp_core
-- Description : Production-Ready, Reusable Gigabit/100M/10M Ethernet + ARP +
--               ICMP Ping + UDP/IPv4 IP Core for Realtek RTL8211F(I) PHY.
--
--               Completely decouples User RX UDP Payload (m_udp_rx_*) from
--               User TX UDP Payload (s_udp_tx_*), both synchronous to
--               i_tx_clk_125m (with Active-High sync reset o_user_rst).
--
--               Includes:
--                 - Block 1 : PHY hardware reset sequencer & multi-speed TX clk
--                 - Block 2 : MDIO master, PHYID check, auto link/speed + manual MDIO port
--                 - Block 3 : RGMII ODDR / IDDR / BUFG / configurable IDELAYE2
--                 - Block 4 : IEEE 802.3 TX/RX MAC + parallel 8-bit CRC-32
--                 - Block 5 : Industrial 8 KB BRAM Packet CDC FIFO + ARP/Ping responder
--                 - Block 6 : Hardware UDP RX/TX + 2-to-1 Packet TX Arbiter
--
--               Xilinx UG949/UG901 compliant: ZERO variables, ZERO custom functions,
--               ZERO booleans, 100% integer/positive generics (Vivado IPI ready).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

library unisim;
use unisim.vcomponents.all;

entity rtl8211f_udp_core is
    generic (
        -- System & PHY Configuration
        G_SYS_CLK_FREQ_HZ : positive                 := 100_000_000;
        G_EXT_RST_ACTIVE  : integer range 0 to 1     := 0;  -- 0=Active-Low, 1=Active-High
        G_PHY_ADDR        : integer range 0 to 31    := 0;  -- 0=RTL8211F broadcast, or strap 1..7

        -- RGMII RX Delay Tuning (set to your board's centered eye-margin tap)
        G_RX_IDELAY_EN    : integer range 0 to 1     := 1;
        G_RX_IDELAY_TAPS  : integer range 0 to 31    := 18;
        G_RXC_INVERT      : integer range 0 to 1     := 0;
        G_INST_IDELAYCTRL : integer range 0 to 1     := 1;

        -- Industrial RX Packet Buffer Depth (13 -> 8 KB = holds 5+ full 1522B frames!)
        G_RX_FIFO_ADDR_W  : integer range 11 to 14   := 13;

        -- FPGA Network Identity (Default: MAC 02:00:00:11:22:33, IP 192.168.1.50)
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

        -- UDP RX Filter (set G_UDP_RX_PORT = 0 to accept ANY destination UDP port)
        G_UDP_RX_PORT     : integer range 0 to 65535 := 5000;
        G_UDP_ALLOW_BCAST : integer range 0 to 1     := 1
    );
    port (
        -- Clocks & External Reset (from Vivado Clocking Wizard)
        i_sys_clk        : in    std_logic; -- Management / MDIO clock (e.g., 100 MHz)
        i_tx_clk_125m    : in    std_logic; -- 125 MHz (0 deg) ? ALSO User RX/TX Application Clock!
        i_tx_clk_125m_90 : in    std_logic; -- 125 MHz (+90 deg if TXDLY=0, else tie to i_tx_clk_125m)
        i_ref_clk_200m   : in    std_logic; -- 200 MHz for IDELAYCTRL (tie '0' if G_RX_IDELAY_EN=0)
        i_pll_locked     : in    std_logic; -- Clocking Wizard 'locked'
        i_ext_rst        : in    std_logic; -- External board reset
        i_phy_reinit_req : in    std_logic; -- Optional manual/SW PHY hardware reset trigger

        -- Synchronized Active-High Resets for User Logic
        o_sys_rst        : out   std_logic; -- Sync reset in i_sys_clk domain
        o_user_rst       : out   std_logic; -- Sync reset in i_tx_clk_125m domain (for User UDP RX/TX!)

        -- =====================================================================
        -- USER UDP RX INTERFACE (in i_tx_clk_125m domain ? decoupled from TX!)
        -- =====================================================================
        m_udp_rx_tdata   : out   std_logic_vector(7 downto 0);
        m_udp_rx_tvalid  : out   std_logic;
        m_udp_rx_tlast   : out   std_logic;
        o_rx_src_mac     : out   std_logic_vector(47 downto 0); -- Sender MAC
        o_rx_src_ip      : out   std_logic_vector(31 downto 0); -- Sender IP
        o_rx_src_port    : out   std_logic_vector(15 downto 0); -- Sender UDP port
        o_rx_pay_len     : out   std_logic_vector(15 downto 0); -- Exact payload byte count
        o_udp_rx_done    : out   std_logic;                     -- 1-cycle pulse on end of UDP RX

        -- =====================================================================
        -- USER UDP TX INTERFACE (in i_tx_clk_125m domain ? decoupled from RX!)
        -- =====================================================================
        i_tx_dst_mac     : in    std_logic_vector(47 downto 0); -- Destination MAC
        i_tx_dst_ip      : in    std_logic_vector(31 downto 0); -- Destination IP
        i_tx_src_port    : in    std_logic_vector(15 downto 0); -- Source UDP port
        i_tx_dst_port    : in    std_logic_vector(15 downto 0); -- Destination UDP port
        i_tx_pay_len     : in    std_logic_vector(15 downto 0); -- Exact payload byte count (1..1472)
        s_udp_tx_tdata   : in    std_logic_vector(7 downto 0);
        s_udp_tx_tvalid  : in    std_logic;
        s_udp_tx_tlast   : in    std_logic;
        s_udp_tx_tready  : out   std_logic;
        o_udp_tx_done    : out   std_logic;                     -- 1-cycle pulse on end of UDP TX

        -- =====================================================================
        -- OPTIONAL MANUAL MDIO REGISTER PORT (in i_sys_clk domain; tie inputs '0' if unused)
        -- =====================================================================
        i_mdio_usr_req   : in    std_logic;
        i_mdio_usr_wr    : in    std_logic;                     -- '1'=Write, '0'=Read
        i_mdio_usr_reg   : in    std_logic_vector(4 downto 0);
        i_mdio_usr_wdata : in    std_logic_vector(15 downto 0);
        o_mdio_usr_rdata : out   std_logic_vector(15 downto 0);
        o_mdio_usr_busy  : out   std_logic;
        o_mdio_usr_done  : out   std_logic;
        o_mdio_usr_err   : out   std_logic;

        -- =====================================================================
        -- INDUSTRIAL STATUS & DIAGNOSTIC OUTPUTS
        -- =====================================================================
        o_phy_id_ok      : out   std_logic;                     -- i_sys_clk domain: RTL8211F detected
        o_link_up        : out   std_logic;                     -- i_sys_clk domain: Ethernet link UP
        o_link_duplex    : out   std_logic;                     -- i_sys_clk domain: '1'=Full, '0'=Half
        o_link_speed     : out   std_logic_vector(1 downto 0);  -- i_sys_clk domain: "00"=10M,"01"=100M,"10"=1000M
        o_arp_reply      : out   std_logic;                     -- i_tx_clk_125m domain: 1-cycle pulse
        o_ping_reply     : out   std_logic;                     -- i_tx_clk_125m domain: 1-cycle pulse
        o_tx_underrun    : out   std_logic;                     -- i_tx_clk_125m domain: TX underrun fault
        o_rx_clk_dbg     : out   std_logic;                     -- BUFG RX clock (for RX error counters below)
        o_rx_pkt_good    : out   std_logic;                     -- o_rx_clk_dbg domain: CRC-OK frame pulse
        o_rx_pkt_bad     : out   std_logic;                     -- o_rx_clk_dbg domain: CRC/ER/len error pulse
        o_rx_fifo_ovf    : out   std_logic;                     -- o_rx_clk_dbg domain: RX FIFO overflow drop

        -- =====================================================================
        -- PHYSICAL RTL8211F(I) PINS
        -- =====================================================================
        o_phy_rst_n      : out   std_logic;
        o_phy_mdc        : out   std_logic;
        io_phy_mdio      : inout std_logic;
        o_rgmii_txc      : out   std_logic;
        o_rgmii_txctl    : out   std_logic;
        o_rgmii_txd      : out   std_logic_vector(3 downto 0);
        i_rgmii_rxc      : in    std_logic;
        i_rgmii_rxctl    : in    std_logic;
        i_rgmii_rxd      : in    std_logic_vector(3 downto 0)
    );
end entity rtl8211f_udp_core;

architecture rtl of rtl8211f_udp_core is

    signal s_sys_rst      : std_logic;
    signal s_tx_rst       : std_logic;
    signal s_rx_rst       : std_logic;
    signal s_rx_clk       : std_logic;
    signal s_phy_ready    : std_logic;
    signal s_link_speed   : std_logic_vector(1 downto 0);

    signal s_tx_clk_en    : std_logic;
    signal s_txc_ddr_h    : std_logic;
    signal s_txc_ddr_l    : std_logic;

    signal s_mdio_i       : std_logic;
    signal s_mdio_o       : std_logic;
    signal s_mdio_t       : std_logic;

    signal s_rgmii_tx_stb : std_logic;
    signal s_mac_tx_en    : std_logic;
    signal s_mac_tx_er    : std_logic;
    signal s_mac_tx_data  : std_logic_vector(7 downto 0);

    signal s_mac_rx_dv    : std_logic;
    signal s_mac_rx_en    : std_logic;
    signal s_mac_rx_er    : std_logic;
    signal s_mac_rx_data  : std_logic_vector(7 downto 0);

    signal s_rx_tdata     : std_logic_vector(7 downto 0);
    signal s_rx_tvalid    : std_logic;
    signal s_rx_tlast     : std_logic;
    signal s_rx_tuser     : std_logic;

    signal s_fifo_tdata   : std_logic_vector(7 downto 0);
    signal s_fifo_tvalid  : std_logic;
    signal s_fifo_tlast   : std_logic;
    signal s_fifo_tready  : std_logic;
    signal s_rx_bus_fire  : std_logic;

    signal s_arp_tx_d     : std_logic_vector(7 downto 0);
    signal s_arp_tx_v     : std_logic;
    signal s_arp_tx_l     : std_logic;
    signal s_arp_tx_r     : std_logic;

    signal s_udp_tx_d     : std_logic_vector(7 downto 0);
    signal s_udp_tx_v     : std_logic;
    signal s_udp_tx_l     : std_logic;
    signal s_udp_tx_r     : std_logic;

    signal s_arb_d        : std_logic_vector(7 downto 0);
    signal s_arb_v        : std_logic;
    signal s_arb_l        : std_logic;
    signal s_arb_r        : std_logic;

begin

    -- Block 1: Clock & Reset Management
    u_clk_rst : entity work.phy_clk_rst_top
        generic map (
            G_SYS_CLK_FREQ_HZ => G_SYS_CLK_FREQ_HZ,
            G_RST_ASSERT_US   => 15_000,
            G_POST_WAIT_US    => 35_000,
            G_EXT_RST_ACTIVE  => G_EXT_RST_ACTIVE,
            G_PHY_RST_ACTIVE  => 0,
            G_RST_SYNC_STAGES => 3,
            G_DEFAULT_SPEED   => 2,
            G_HEARTBEAT_BITS  => 25
        )
        port map (
            i_sys_clk => i_sys_clk, i_tx_clk_125m => i_tx_clk_125m, i_rx_clk => s_rx_clk,
            i_ext_rst => i_ext_rst, i_pll_locked => i_pll_locked,
            i_phy_reinit_req => i_phy_reinit_req, i_speed => s_link_speed,
            o_sys_rst => s_sys_rst, o_tx_rst => s_tx_rst, o_rx_rst => s_rx_rst,
            o_phy_rst => o_phy_rst_n, o_phy_ready => s_phy_ready,
            o_tx_clk_en => s_tx_clk_en, o_txc_ddr_h => s_txc_ddr_h, o_txc_ddr_l => s_txc_ddr_l,
            o_rx_clk_heartbeat => open
        );

    -- Block 2: MDIO Management & Status Poller
    u_mdio_ctrl : entity work.phy_mdio_ctrl
        generic map (
            G_CLK_FREQ_HZ => G_SYS_CLK_FREQ_HZ, G_MDC_FREQ_HZ => 2_000_000,
            G_PHY_ADDR => G_PHY_ADDR, G_EXPECTED_PHYID1 => 16#001C#,
            G_STATUS_REG_ADDR => 26, G_POLL_ENABLE => 1, G_POLL_INTERVAL_US => 100_000
        )
        port map (
            i_clk => i_sys_clk, i_rst => s_sys_rst, i_phy_ready => s_phy_ready,
            i_usr_req => i_mdio_usr_req, i_usr_wr_rd_n => i_mdio_usr_wr,
            i_usr_reg_addr => i_mdio_usr_reg, i_usr_wdata => i_mdio_usr_wdata,
            o_usr_rdata => o_mdio_usr_rdata, o_usr_busy => o_mdio_usr_busy,
            o_usr_done => o_mdio_usr_done, o_usr_ack_err => o_mdio_usr_err,
            o_phy_id1 => open, o_phy_id2 => open, o_phy_id_ok => o_phy_id_ok,
            o_aneg_done => open, o_link_up => o_link_up, o_link_duplex => o_link_duplex,
            o_link_speed => s_link_speed,
            o_mdc => o_phy_mdc, i_mdio_i => s_mdio_i, o_mdio_o => s_mdio_o, o_mdio_t => s_mdio_t
        );

    u_mdio_iobuf : IOBUF
        port map (I => s_mdio_o, O => s_mdio_i, T => s_mdio_t, IO => io_phy_mdio);

    -- Block 3: RGMII Physical Layer
    u_rgmii_if : entity work.rgmii_if_top
        generic map (
            G_DEFAULT_SPEED => 2, G_RX_IDELAY_EN => G_RX_IDELAY_EN, G_RX_IDELAY_TAPS => G_RX_IDELAY_TAPS,
            G_RXC_INVERT => G_RXC_INVERT, G_IDELAY_REFCLK_MHZ => 200, G_INST_IDELAYCTRL => G_INST_IDELAYCTRL
        )
        port map (
            i_tx_clk => i_tx_clk_125m, i_tx_clk_90 => i_tx_clk_125m_90, i_tx_rst => s_tx_rst,
            o_rx_clk => s_rx_clk, i_rx_rst => s_rx_rst,
            i_ref_clk_200m => i_ref_clk_200m, i_ref_rst => s_sys_rst, o_idelay_rdy => open,
            i_speed => s_link_speed, i_tx_clk_en => s_tx_clk_en,
            i_txc_ddr_h => s_txc_ddr_h, i_txc_ddr_l => s_txc_ddr_l,
            o_mac_tx_en => s_rgmii_tx_stb, i_mac_tx_en => s_mac_tx_en, i_mac_tx_er => s_mac_tx_er, i_mac_tx_data => s_mac_tx_data,
            o_mac_rx_dv => s_mac_rx_dv, o_mac_rx_en => s_mac_rx_en, o_mac_rx_er => s_mac_rx_er, o_mac_rx_data => s_mac_rx_data,
            o_rgmii_txc => o_rgmii_txc, o_rgmii_txctl => o_rgmii_txctl, o_rgmii_txd => o_rgmii_txd,
            i_rgmii_rxc => i_rgmii_rxc, i_rgmii_rxctl => i_rgmii_rxctl, i_rgmii_rxd => i_rgmii_rxd
        );

    -- Block 4: Ethernet MAC (TX + RX + CRC-32)
    u_eth_mac : entity work.eth_mac_top
        generic map (G_MIN_PAYLOAD_BYTES => 60, G_MAX_FRAME_BYTES => 1522, G_IFG_BYTES => 12)
        port map (
            i_tx_clk => i_tx_clk_125m, i_tx_rst => s_tx_rst,
            i_rx_clk => s_rx_clk, i_rx_rst => s_rx_rst,
            s_axis_tdata => s_arb_d, s_axis_tvalid => s_arb_v, s_axis_tlast => s_arb_l, s_axis_tready => s_arb_r,
            m_axis_tdata => s_rx_tdata, m_axis_tvalid => s_rx_tvalid, m_axis_tlast => s_rx_tlast, m_axis_tuser => s_rx_tuser,
            i_mac_tx_en => s_rgmii_tx_stb, o_mac_tx_en => s_mac_tx_en, o_mac_tx_er => s_mac_tx_er, o_mac_tx_data => s_mac_tx_data,
            i_mac_rx_dv => s_mac_rx_dv, i_mac_rx_en => s_mac_rx_en, i_mac_rx_er => s_mac_rx_er, i_mac_rx_data => s_mac_rx_data,
            o_tx_pkt_done => open, o_tx_underrun => o_tx_underrun,
            o_rx_pkt_good => o_rx_pkt_good, o_rx_pkt_bad => o_rx_pkt_bad
        );

    -- Block 5A: Industrial 8 KB RX Packet Async CDC FIFO
    u_rx_cdc_fifo : entity work.eth_axis_async_fifo
        generic map (G_ADDR_WIDTH => G_RX_FIFO_ADDR_W)
        port map (
            i_wr_clk => s_rx_clk, i_wr_rst => s_rx_rst,
            s_axis_tdata => s_rx_tdata, s_axis_tvalid => s_rx_tvalid, s_axis_tlast => s_rx_tlast, s_axis_tuser => s_rx_tuser,
            o_wr_drop_ovf => o_rx_fifo_ovf,
            i_rd_clk => i_tx_clk_125m, i_rd_rst => s_tx_rst,
            m_axis_tdata => s_fifo_tdata, m_axis_tvalid => s_fifo_tvalid, m_axis_tlast => s_fifo_tlast, m_axis_tready => s_fifo_tready
        );

    s_rx_bus_fire <= s_fifo_tvalid and s_fifo_tready;

    -- Block 5B: Built-in Hardware ARP & ICMP Ping Responder
    u_arp_ping : entity work.eth_arp_ping_responder
        generic map (
            G_FPGA_MAC_B0 => G_FPGA_MAC_B0, G_FPGA_MAC_B1 => G_FPGA_MAC_B1, G_FPGA_MAC_B2 => G_FPGA_MAC_B2,
            G_FPGA_MAC_B3 => G_FPGA_MAC_B3, G_FPGA_MAC_B4 => G_FPGA_MAC_B4, G_FPGA_MAC_B5 => G_FPGA_MAC_B5,
            G_FPGA_IP_B0  => G_FPGA_IP_B0,  G_FPGA_IP_B1  => G_FPGA_IP_B1,
            G_FPGA_IP_B2  => G_FPGA_IP_B2,  G_FPGA_IP_B3  => G_FPGA_IP_B3,
            G_BUF_ADDR_W  => 11
        )
        port map (
            i_clk => i_tx_clk_125m, i_rst => s_tx_rst,
            s_axis_tdata => s_fifo_tdata, s_axis_tvalid => s_fifo_tvalid, s_axis_tlast => s_fifo_tlast, s_axis_tready => s_fifo_tready,
            m_axis_tdata => s_arp_tx_d, m_axis_tvalid => s_arp_tx_v, m_axis_tlast => s_arp_tx_l, m_axis_tready => s_arp_tx_r,
            o_arp_reply => o_arp_reply, o_ping_reply => o_ping_reply
        );

    -- Block 6A: User UDP RX (decoupled directly to external User RX ports!)
    u_udp_rx : entity work.eth_udp_rx
        generic map (
            G_FPGA_MAC_B0 => G_FPGA_MAC_B0, G_FPGA_MAC_B1 => G_FPGA_MAC_B1, G_FPGA_MAC_B2 => G_FPGA_MAC_B2,
            G_FPGA_MAC_B3 => G_FPGA_MAC_B3, G_FPGA_MAC_B4 => G_FPGA_MAC_B4, G_FPGA_MAC_B5 => G_FPGA_MAC_B5,
            G_FPGA_IP_B0  => G_FPGA_IP_B0,  G_FPGA_IP_B1  => G_FPGA_IP_B1,
            G_FPGA_IP_B2  => G_FPGA_IP_B2,  G_FPGA_IP_B3  => G_FPGA_IP_B3,
            G_UDP_RX_PORT => G_UDP_RX_PORT, G_ALLOW_BCAST => G_UDP_ALLOW_BCAST
        )
        port map (
            i_clk => i_tx_clk_125m, i_rst => s_tx_rst,
            s_axis_tdata => s_fifo_tdata, s_axis_tvalid => s_rx_bus_fire, s_axis_tlast => s_fifo_tlast,
            m_udp_tdata => m_udp_rx_tdata, m_udp_tvalid => m_udp_rx_tvalid, m_udp_tlast => m_udp_rx_tlast,
            o_rx_src_mac => o_rx_src_mac, o_rx_src_ip => o_rx_src_ip,
            o_rx_src_port => o_rx_src_port, o_rx_pay_len => o_rx_pay_len,
            o_udp_rx_done => o_udp_rx_done
        );

    -- Block 6B: User UDP TX (decoupled directly from external User TX ports!)
    u_udp_tx : entity work.eth_udp_tx
        generic map (
            G_FPGA_MAC_B0 => G_FPGA_MAC_B0, G_FPGA_MAC_B1 => G_FPGA_MAC_B1, G_FPGA_MAC_B2 => G_FPGA_MAC_B2,
            G_FPGA_MAC_B3 => G_FPGA_MAC_B3, G_FPGA_MAC_B4 => G_FPGA_MAC_B4, G_FPGA_MAC_B5 => G_FPGA_MAC_B5,
            G_FPGA_IP_B0  => G_FPGA_IP_B0,  G_FPGA_IP_B1  => G_FPGA_IP_B1,
            G_FPGA_IP_B2  => G_FPGA_IP_B2,  G_FPGA_IP_B3  => G_FPGA_IP_B3
        )
        port map (
            i_clk => i_tx_clk_125m, i_rst => s_tx_rst,
            i_dst_mac => i_tx_dst_mac, i_dst_ip => i_tx_dst_ip,
            i_src_port => i_tx_src_port, i_dst_port => i_tx_dst_port,
            i_payload_len => i_tx_pay_len,
            s_udp_tdata => s_udp_tx_tdata, s_udp_tvalid => s_udp_tx_tvalid,
            s_udp_tlast => s_udp_tx_tlast, s_udp_tready => s_udp_tx_tready,
            m_axis_tdata => s_udp_tx_d, m_axis_tvalid => s_udp_tx_v,
            m_axis_tlast => s_udp_tx_l, m_axis_tready => s_udp_tx_r,
            o_udp_tx_done => o_udp_tx_done
        );

    -- Block 6C: 2-to-1 Packet TX Arbiter
    u_tx_arb : entity work.eth_axis_tx_arbiter
        port map (
            i_clk => i_tx_clk_125m, i_rst => s_tx_rst,
            s0_axis_tdata => s_arp_tx_d, s0_axis_tvalid => s_arp_tx_v, s0_axis_tlast => s_arp_tx_l, s0_axis_tready => s_arp_tx_r,
            s1_axis_tdata => s_udp_tx_d, s1_axis_tvalid => s_udp_tx_v, s1_axis_tlast => s_udp_tx_l, s1_axis_tready => s_udp_tx_r,
            m_axis_tdata => s_arb_d, m_axis_tvalid => s_arb_v, m_axis_tlast => s_arb_l, m_axis_tready => s_arb_r
        );

    o_sys_rst    <= s_sys_rst;
    o_user_rst   <= s_tx_rst;
    o_link_speed <= s_link_speed;
    o_rx_clk_dbg <= s_rx_clk;

end architecture rtl;