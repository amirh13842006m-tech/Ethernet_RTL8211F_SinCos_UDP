--------------------------------------------------------------------------------
-- Module Name : eth_sincos_udp_app
-- Description : Complete User Application Layer connecting directly to
--               rtl8211f_udp_core's decoupled UDP RX & TX ports (i_tx_clk_125m):
--                 - udp_cmd_parser       : Decodes 5-byte PC GUI control frames
--                 - udp_sincos_tx_engine : Streams framed Q1.15 Sin/Cos UDP packets
--
--               Xilinx UG949/UG901 compliant: ZERO variables, ZERO functions,
--               ZERO booleans, 100% integer/positive generics.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eth_sincos_udp_app is
    generic (
        G_SAMPLES_PER_PKT : integer range 1 to 244   := 100;
        G_PKT_PERIOD_CLKS : positive                 := 2_500_000;
        G_MID_MARKER_B0   : integer range 0 to 255   := 16#CD#;
        G_MID_MARKER_B1   : integer range 0 to 255   := 16#AB#;
        G_END_MARKER_B0   : integer range 0 to 255   := 16#EF#;
        G_END_MARKER_B1   : integer range 0 to 255   := 16#CD#;
        G_UDP_SRC_PORT    : integer range 1 to 65535 := 5000;
        G_USE_FIXED_PORT  : integer range 0 to 1     := 0;
        G_FIXED_DST_PORT  : integer range 1 to 65535 := 5001
    );
    port (
        i_clk           : in  std_logic; -- 125 MHz User UDP Clock (i_tx_clk_125m)
        i_rst           : in  std_logic; -- Active-High sync reset (o_user_rst)

        -- From rtl8211f_udp_core User UDP RX
        s_udp_rx_tdata  : in  std_logic_vector(7 downto 0);
        s_udp_rx_tvalid : in  std_logic;
        s_udp_rx_tlast  : in  std_logic;
        i_rx_src_mac    : in  std_logic_vector(47 downto 0);
        i_rx_src_ip     : in  std_logic_vector(31 downto 0);
        i_rx_src_port   : in  std_logic_vector(15 downto 0);

        -- To rtl8211f_udp_core User UDP TX
        o_tx_dst_mac    : out std_logic_vector(47 downto 0);
        o_tx_dst_ip     : out std_logic_vector(31 downto 0);
        o_tx_src_port   : out std_logic_vector(15 downto 0);
        o_tx_dst_port   : out std_logic_vector(15 downto 0);
        o_tx_pay_len    : out std_logic_vector(15 downto 0);
        m_udp_tx_tdata  : out std_logic_vector(7 downto 0);
        m_udp_tx_tvalid : out std_logic;
        m_udp_tx_tlast  : out std_logic;
        m_udp_tx_tready : in  std_logic;
        i_udp_tx_done   : in  std_logic;

        -- Diagnostic Status Outputs
        o_run_en        : out std_logic;
        o_freq_step     : out signed(15 downto 0);
        o_cmd_valid     : out std_logic;
        o_cmd_err       : out std_logic
    );
end entity eth_sincos_udp_app;

architecture rtl of eth_sincos_udp_app is

    signal s_run_en    : std_logic;
    signal s_freq_step : signed(15 downto 0);
    signal s_dst_mac   : std_logic_vector(47 downto 0);
    signal s_dst_ip    : std_logic_vector(31 downto 0);
    signal s_dst_port  : std_logic_vector(15 downto 0);
    signal s_dst_valid : std_logic;

begin

    u_cmd_parser : entity work.udp_cmd_parser
        port map (
            i_clk         => i_clk,
            i_rst         => i_rst,
            s_udp_tdata   => s_udp_rx_tdata,
            s_udp_tvalid  => s_udp_rx_tvalid,
            s_udp_tlast   => s_udp_rx_tlast,
            i_rx_src_mac  => i_rx_src_mac,
            i_rx_src_ip   => i_rx_src_ip,
            i_rx_src_port => i_rx_src_port,
            o_run_en      => s_run_en,
            o_freq_step   => s_freq_step,
            o_dst_mac     => s_dst_mac,
            o_dst_ip      => s_dst_ip,
            o_dst_port    => s_dst_port,
            o_dst_valid   => s_dst_valid,
            o_cmd_valid   => o_cmd_valid,
            o_cmd_err     => o_cmd_err
        );

    u_tx_engine : entity work.udp_sincos_tx_engine
        generic map (
            G_SAMPLES_PER_PKT => G_SAMPLES_PER_PKT,
            G_PKT_PERIOD_CLKS => G_PKT_PERIOD_CLKS,
            G_MID_MARKER_B0   => G_MID_MARKER_B0,
            G_MID_MARKER_B1   => G_MID_MARKER_B1,
            G_END_MARKER_B0   => G_END_MARKER_B0,
            G_END_MARKER_B1   => G_END_MARKER_B1,
            G_UDP_SRC_PORT    => G_UDP_SRC_PORT,
            G_USE_FIXED_PORT  => G_USE_FIXED_PORT,
            G_FIXED_DST_PORT  => G_FIXED_DST_PORT
        )
        port map (
            i_clk           => i_clk,
            i_rst           => i_rst,
            i_run_en        => s_run_en,
            i_freq_step     => s_freq_step,
            i_dst_mac       => s_dst_mac,
            i_dst_ip        => s_dst_ip,
            i_dst_port      => s_dst_port,
            i_dst_valid     => s_dst_valid,
            o_tx_dst_mac    => o_tx_dst_mac,
            o_tx_dst_ip     => o_tx_dst_ip,
            o_tx_src_port   => o_tx_src_port,
            o_tx_dst_port   => o_tx_dst_port,
            o_tx_pay_len    => o_tx_pay_len,
            m_udp_tx_tdata  => m_udp_tx_tdata,
            m_udp_tx_tvalid => m_udp_tx_tvalid,
            m_udp_tx_tlast  => m_udp_tx_tlast,
            m_udp_tx_tready => m_udp_tx_tready,
            i_udp_tx_done   => i_udp_tx_done
        );

    o_run_en    <= s_run_en;
    o_freq_step <= s_freq_step;

end architecture rtl;
