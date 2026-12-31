--------------------------------------------------------------------------------
-- Module Name : eth_mac_top
-- Description : Complete Ethernet MAC Block (Block 4) combining eth_mac_tx
--               and eth_mac_rx with standard 8-bit AXI4-Stream interfaces.
--               100% Vivado Block Design & UG949/UG901 compatible.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

entity eth_mac_top is
    generic (
        G_MIN_PAYLOAD_BYTES : positive := 60;   -- 60 -> 64-byte IEEE 802.3 minimum frame
        G_MAX_FRAME_BYTES   : positive := 1522; -- 1518 standard + 4-byte VLAN tag
        G_IFG_BYTES         : positive := 12    -- 12 bytes = 96 bit-times minimum IFG
    );
    port (
        -- TX Clock & Reset (125 MHz domain from Clocking Wizard + Block 1)
        i_tx_clk      : in  std_logic;
        i_tx_rst      : in  std_logic;

        -- RX Clock & Reset (BUFG RXC domain from Block 3 + Block 1)
        i_rx_clk      : in  std_logic;
        i_rx_rst      : in  std_logic;

        -- AXI4-Stream TX Slave (in i_tx_clk domain)
        s_axis_tdata  : in  std_logic_vector(7 downto 0);
        s_axis_tvalid : in  std_logic;
        s_axis_tlast  : in  std_logic;
        s_axis_tready : out std_logic;

        -- AXI4-Stream RX Master (in i_rx_clk domain)
        m_axis_tdata  : out std_logic_vector(7 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tlast  : out std_logic;
        m_axis_tuser  : out std_logic; -- '0'=GOOD frame, '1'=BAD frame on tlast='1'

        -- Block 3 (rgmii_if_top) Byte Interface
        i_mac_tx_en   : in  std_logic;
        o_mac_tx_en   : out std_logic;
        o_mac_tx_er   : out std_logic;
        o_mac_tx_data : out std_logic_vector(7 downto 0);

        i_mac_rx_dv   : in  std_logic;
        i_mac_rx_en   : in  std_logic;
        i_mac_rx_er   : in  std_logic;
        i_mac_rx_data : in  std_logic_vector(7 downto 0);

        -- Diagnostic Status Pulses
        o_tx_pkt_done : out std_logic;
        o_tx_underrun : out std_logic;
        o_rx_pkt_good : out std_logic;
        o_rx_pkt_bad  : out std_logic
    );
end entity eth_mac_top;

architecture rtl of eth_mac_top is
begin

    u_eth_mac_tx : entity work.eth_mac_tx
        generic map (
            G_MIN_PAYLOAD_BYTES => G_MIN_PAYLOAD_BYTES,
            G_IFG_BYTES         => G_IFG_BYTES
        )
        port map (
            i_tx_clk      => i_tx_clk,
            i_tx_rst      => i_tx_rst,
            s_axis_tdata  => s_axis_tdata,
            s_axis_tvalid => s_axis_tvalid,
            s_axis_tlast  => s_axis_tlast,
            s_axis_tready => s_axis_tready,
            i_mac_tx_en   => i_mac_tx_en,
            o_tx_en       => o_mac_tx_en,
            o_tx_er       => o_mac_tx_er,
            o_tx_data     => o_mac_tx_data,
            o_tx_pkt_done => o_tx_pkt_done,
            o_tx_underrun => o_tx_underrun
        );

    u_eth_mac_rx : entity work.eth_mac_rx
        generic map (
            G_MIN_PAYLOAD_BYTES => G_MIN_PAYLOAD_BYTES,
            G_MAX_FRAME_BYTES   => G_MAX_FRAME_BYTES
        )
        port map (
            i_rx_clk      => i_rx_clk,
            i_rx_rst      => i_rx_rst,
            i_rx_dv       => i_mac_rx_dv,
            i_rx_en       => i_mac_rx_en,
            i_rx_er       => i_mac_rx_er,
            i_rx_data     => i_mac_rx_data,
            m_axis_tdata  => m_axis_tdata,
            m_axis_tvalid => m_axis_tvalid,
            m_axis_tlast  => m_axis_tlast,
            m_axis_tuser  => m_axis_tuser,
            o_rx_pkt_good => o_rx_pkt_good,
            o_rx_pkt_bad  => o_rx_pkt_bad
        );

end architecture rtl;