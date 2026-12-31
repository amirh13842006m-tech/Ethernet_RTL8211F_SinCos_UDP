--------------------------------------------------------------------------------
-- Module Name : eth_arp_ping_responder
-- Description : Hardware RFC 826 ARP Responder + RFC 792/1624 ICMP Ping Echo
--               Responder operating in a single clock domain (i_clk = 125 MHz).
--               Intended to sit between eth_axis_async_fifo (RX) and eth_mac_tx.
--
--               Features:
--                 - Fully generic FPGA MAC & IPv4 address (pure integer generics)
--                 - Responds to ARP Requests (Who has G_FPGA_IP?) with ARP Reply
--                 - Responds to ICMP Echo Requests (Ping) of ANY size up to 1518B
--                 - Exact RFC 1624 incremental ICMP checksum update (+0x0800 with carry)
--                 - Preserves valid IPv4 header checksum automatically via Src/Dst IP swap
--                 - Infers 1x Xilinx RAMB18E1, zero bubbles, 1 Gbps line rate
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eth_arp_ping_responder is
    generic (
        -- FPGA MAC Address (Default: 02:00:00:11:22:33, locally administered unicast)
        G_FPGA_MAC_B0 : integer range 0 to 255 := 16#02#;
        G_FPGA_MAC_B1 : integer range 0 to 255 := 16#00#;
        G_FPGA_MAC_B2 : integer range 0 to 255 := 16#00#;
        G_FPGA_MAC_B3 : integer range 0 to 255 := 16#11#;
        G_FPGA_MAC_B4 : integer range 0 to 255 := 16#22#;
        G_FPGA_MAC_B5 : integer range 0 to 255 := 16#33#;

        -- FPGA IPv4 Address (Default: 192.168.1.50; change to e.g. 169.254.21.50 if direct to PC!)
        G_FPGA_IP_B0  : integer range 0 to 255 := 192;
        G_FPGA_IP_B1  : integer range 0 to 255 := 168;
        G_FPGA_IP_B2  : integer range 0 to 255 := 1;
        G_FPGA_IP_B3  : integer range 0 to 255 := 50;

        G_BUF_ADDR_W  : integer range 8 to 12  := 11 -- 2048-byte packet buffer (1x RAMB18E1)
    );
    port (
        i_clk         : in  std_logic;                    -- 125 MHz TX clock
        i_rst         : in  std_logic;                    -- Active-High synchronous reset

        -- AXI4-Stream Slave (CRC-verified frames from eth_axis_async_fifo)
        s_axis_tdata  : in  std_logic_vector(7 downto 0);
        s_axis_tvalid : in  std_logic;
        s_axis_tlast  : in  std_logic;
        s_axis_tready : out std_logic;

        -- AXI4-Stream Master (ARP/ICMP reply frames to eth_mac_tx)
        m_axis_tdata  : out std_logic_vector(7 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tlast  : out std_logic;
        m_axis_tready : in  std_logic;

        -- Diagnostic Pulses (connect to board LEDs or counters)
        o_arp_reply   : out std_logic;                    -- 1-cycle pulse on each ARP Reply sent
        o_ping_reply  : out std_logic                     -- 1-cycle pulse on each ICMP Ping Reply sent
    );
end entity eth_arp_ping_responder;

architecture rtl of eth_arp_ping_responder is

    constant C_BUF_DEPTH : positive := 2 ** G_BUF_ADDR_W;

    constant C_MAC_0 : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_MAC_B0, 8));
    constant C_MAC_1 : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_MAC_B1, 8));
    constant C_MAC_2 : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_MAC_B2, 8));
    constant C_MAC_3 : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_MAC_B3, 8));
    constant C_MAC_4 : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_MAC_B4, 8));
    constant C_MAC_5 : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_MAC_B5, 8));

    constant C_IP_0  : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_IP_B0, 8));
    constant C_IP_1  : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_IP_B1, 8));
    constant C_IP_2  : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_IP_B2, 8));
    constant C_IP_3  : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_FPGA_IP_B3, 8));

    -- Single-clock Simple Dual-Port BRAM storing incoming Ping frame
    type t_pkt_ram is array (0 to C_BUF_DEPTH - 1) of std_logic_vector(7 downto 0);
    signal r_pkt_ram : t_pkt_ram := (others => (others => '0'));

    attribute RAM_STYLE : string;
    attribute RAM_STYLE of r_pkt_ram : signal is "block";

    type t_state is (ST_RX, ST_PREP_PING, ST_TX_ARP, ST_TX_PING);

    signal r_state          : t_state := ST_RX;

    -- RX parser & buffer write state
    signal r_rx_idx         : unsigned(G_BUF_ADDR_W downto 0) := (others => '0');
    signal r_rx_ovf         : std_logic := '0';
    signal r_dst_bcast_ok   : std_logic := '1';
    signal r_dst_mine_ok    : std_logic := '1';
    signal r_is_arp         : std_logic := '1';
    signal r_is_ping        : std_logic := '1';

    -- Latched peer headers
    signal r_peer_mac_0     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_peer_mac_1     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_peer_mac_2     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_peer_mac_3     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_peer_mac_4     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_peer_mac_5     : std_logic_vector(7 downto 0) := (others => '0');

    signal r_arp_sha_0      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_sha_1      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_sha_2      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_sha_3      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_sha_4      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_sha_5      : std_logic_vector(7 downto 0) := (others => '0');

    signal r_arp_spa_0      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_spa_1      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_spa_2      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_arp_spa_3      : std_logic_vector(7 downto 0) := (others => '0');

    signal r_ip_src_0       : std_logic_vector(7 downto 0) := (others => '0');
    signal r_ip_src_1       : std_logic_vector(7 downto 0) := (others => '0');
    signal r_ip_src_2       : std_logic_vector(7 downto 0) := (others => '0');
    signal r_ip_src_3       : std_logic_vector(7 downto 0) := (others => '0');

    signal r_ip_len         : unsigned(15 downto 0) := (others => '0');
    signal r_icmp_csum      : std_logic_vector(15 downto 0) := (others => '0');
    signal r_icmp_csum_rep  : std_logic_vector(15 downto 0) := (others => '0');

    -- TX state & zero-bubble BRAM read controls
    signal r_tx_idx         : unsigned(G_BUF_ADDR_W - 1 downto 0) := (others => '0');
    signal r_tx_last_idx    : unsigned(G_BUF_ADDR_W - 1 downto 0) := (others => '0');
    signal r_tx_tvalid      : std_logic := '0';
    signal r_tx_tlast       : std_logic := '0';
    signal r_tx_hdr_byte    : std_logic_vector(7 downto 0) := (others => '0');
    signal r_tx_use_bram    : std_logic := '0';
    signal r_bram_q         : std_logic_vector(7 downto 0) := (others => '0');

    signal r_arp_reply      : std_logic := '0';
    signal r_ping_reply     : std_logic := '0';

    signal s_ram_wr_en      : std_logic;
    signal s_ram_rd_en      : std_logic;
    signal s_ram_rd_addr    : unsigned(G_BUF_ADDR_W - 1 downto 0);
    signal s_tx_advance     : std_logic;

begin

    -- Accept RX stream only while in ST_RX
    s_axis_tready <= '1' when r_state = ST_RX else '0';

    -- Dedicated BRAM write port (no reset -> clean Xilinx RAMB18E1 inference)
    s_ram_wr_en <= '1' when (r_state = ST_RX) and (s_axis_tvalid = '1') and
                            (r_rx_idx < to_unsigned(C_BUF_DEPTH, G_BUF_ADDR_W + 1)) else '0';

    p_ram_wr : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if s_ram_wr_en = '1' then
                r_pkt_ram(to_integer(r_rx_idx(G_BUF_ADDR_W - 1 downto 0))) <= s_axis_tdata;
            end if;
        end if;
    end process p_ram_wr;

    -- Dedicated BRAM read port aligned with TX output stage
    s_tx_advance  <= '1' when (r_tx_tvalid = '0') or (m_axis_tready = '1') else '0';
    s_ram_rd_en   <= '1' when (r_state = ST_PREP_PING) or
                              ((r_state = ST_TX_PING) and (s_tx_advance = '1') and (r_tx_tlast = '0')) else '0';
    s_ram_rd_addr <= (others => '0') when r_state = ST_PREP_PING else (r_tx_idx + 1);

    p_ram_rd : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if s_ram_rd_en = '1' then
                r_bram_q <= r_pkt_ram(to_integer(s_ram_rd_addr));
            end if;
        end if;
    end process p_ram_rd;

    -- Main RX Parser & ARP/Ping TX FSM (clock-only sensitivity, Active-High sync reset)
    p_fsm : process(i_clk)
        variable v_rx_len_final : unsigned(G_BUF_ADDR_W downto 0);
        variable v_tot_eth_len  : unsigned(16 downto 0);
        variable v_csum_sum     : unsigned(16 downto 0);
        variable v_next_idx     : unsigned(G_BUF_ADDR_W - 1 downto 0);
        variable v_idx_int      : integer;
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_state         <= ST_RX;
                r_rx_idx        <= (others => '0');
                r_rx_ovf        <= '0';
                r_dst_bcast_ok  <= '1';
                r_dst_mine_ok   <= '1';
                r_is_arp        <= '1';
                r_is_ping       <= '1';
                r_tx_idx        <= (others => '0');
                r_tx_last_idx   <= (others => '0');
                r_tx_tvalid     <= '0';
                r_tx_tlast      <= '0';
                r_tx_hdr_byte   <= (others => '0');
                r_tx_use_bram   <= '0';
                r_arp_reply     <= '0';
                r_ping_reply    <= '0';
                r_ip_len        <= (others => '0');
                r_icmp_csum     <= (others => '0');
                r_icmp_csum_rep <= (others => '0');
            else
                -- Default 1-cycle diagnostic pulses
                r_arp_reply  <= '0';
                r_ping_reply <= '0';

                case r_state is

                    ------------------------------------------------------------
                    -- ST_RX: Store incoming frame in BRAM & parse ARP/ICMP live
                    ------------------------------------------------------------
                    when ST_RX =>
                        r_tx_tvalid   <= '0';
                        r_tx_tlast    <= '0';
                        r_tx_use_bram <= '0';

                        if s_axis_tvalid = '1' then
                            v_idx_int := to_integer(r_rx_idx);

                            -- Check Ethernet Destination MAC (Bytes 0..5)
                            if v_idx_int <= 5 then
                                if s_axis_tdata /= x"FF" then
                                    r_dst_bcast_ok <= '0';
                                end if;
                                if (v_idx_int = 0 and s_axis_tdata /= C_MAC_0) or
                                   (v_idx_int = 1 and s_axis_tdata /= C_MAC_1) or
                                   (v_idx_int = 2 and s_axis_tdata /= C_MAC_2) or
                                   (v_idx_int = 3 and s_axis_tdata /= C_MAC_3) or
                                   (v_idx_int = 4 and s_axis_tdata /= C_MAC_4) or
                                   (v_idx_int = 5 and s_axis_tdata /= C_MAC_5) then
                                    r_dst_mine_ok <= '0';
                                end if;
                            end if;

                            -- Capture Ethernet Source MAC (Bytes 6..11)
                            case v_idx_int is
                                when 6  => r_peer_mac_0 <= s_axis_tdata;
                                when 7  => r_peer_mac_1 <= s_axis_tdata;
                                when 8  => r_peer_mac_2 <= s_axis_tdata;
                                when 9  => r_peer_mac_3 <= s_axis_tdata;
                                when 10 => r_peer_mac_4 <= s_axis_tdata;
                                when 11 => r_peer_mac_5 <= s_axis_tdata;

                                -- EtherType (Bytes 12..13)
                                when 12 =>
                                    if s_axis_tdata /= x"08" then
                                        r_is_arp  <= '0';
                                        r_is_ping <= '0';
                                    end if;
                                when 13 =>
                                    if s_axis_tdata /= x"06" then
                                        r_is_arp <= '0';
                                    end if;
                                    if s_axis_tdata /= x"00" then
                                        r_is_ping <= '0';
                                    end if;

                                -- ARP Fixed Header (14..21) & IPv4 Header (14..25)
                                when 14 =>
                                    if s_axis_tdata /= x"00" then r_is_arp  <= '0'; end if; -- HTYPE MSB
                                    if s_axis_tdata /= x"45" then r_is_ping <= '0'; end if; -- IPv4, IHL=5
                                when 15 =>
                                    if s_axis_tdata /= x"01" then r_is_arp  <= '0'; end if; -- HTYPE LSB
                                when 16 =>
                                    if s_axis_tdata /= x"08" then r_is_arp  <= '0'; end if; -- PTYPE MSB
                                    r_ip_len(15 downto 8) <= unsigned(s_axis_tdata);
                                when 17 =>
                                    if s_axis_tdata /= x"00" then r_is_arp  <= '0'; end if; -- PTYPE LSB
                                    r_ip_len(7 downto 0) <= unsigned(s_axis_tdata);
                                when 18 =>
                                    if s_axis_tdata /= x"06" then r_is_arp  <= '0'; end if; -- HLEN=6
                                when 19 =>
                                    if s_axis_tdata /= x"04" then r_is_arp  <= '0'; end if; -- PLEN=4
                                when 20 =>
                                    if s_axis_tdata /= x"00" then r_is_arp  <= '0'; end if; -- OPER MSB
                                    if (s_axis_tdata and x"3F") /= x"00" then r_is_ping <= '0'; end if; -- No IP frag
                                when 21 =>
                                    if s_axis_tdata /= x"01" then r_is_arp  <= '0'; end if; -- OPER=1 (Req)
                                    if s_axis_tdata /= x"00" then r_is_ping <= '0'; end if; -- Frag offset=0

                                -- ARP Sender MAC (22..27) & IPv4 Protocol (23)
                                when 22 => r_arp_sha_0 <= s_axis_tdata;
                                when 23 =>
                                    r_arp_sha_1 <= s_axis_tdata;
                                    if s_axis_tdata /= x"01" then r_is_ping <= '0'; end if; -- Proto=ICMP (0x01)
                                when 24 => r_arp_sha_2 <= s_axis_tdata;
                                when 25 => r_arp_sha_3 <= s_axis_tdata;
                                when 26 =>
                                    r_arp_sha_4 <= s_axis_tdata;
                                    r_ip_src_0  <= s_axis_tdata;
                                when 27 =>
                                    r_arp_sha_5 <= s_axis_tdata;
                                    r_ip_src_1  <= s_axis_tdata;

                                -- ARP Sender IP (28..31) & IPv4 Src/Dst IP (28..33)
                                when 28 =>
                                    r_arp_spa_0 <= s_axis_tdata;
                                    r_ip_src_2  <= s_axis_tdata;
                                when 29 =>
                                    r_arp_spa_1 <= s_axis_tdata;
                                    r_ip_src_3  <= s_axis_tdata;
                                when 30 =>
                                    r_arp_spa_2 <= s_axis_tdata;
                                    if s_axis_tdata /= C_IP_0 then r_is_ping <= '0'; end if;
                                when 31 =>
                                    r_arp_spa_3 <= s_axis_tdata;
                                    if s_axis_tdata /= C_IP_1 then r_is_ping <= '0'; end if;
                                when 32 =>
                                    if s_axis_tdata /= C_IP_2 then r_is_ping <= '0'; end if;
                                when 33 =>
                                    if s_axis_tdata /= C_IP_3 then r_is_ping <= '0'; end if;

                                -- ICMP Header (34..37)
                                when 34 =>
                                    if s_axis_tdata /= x"08" then r_is_ping <= '0'; end if; -- Echo Request
                                when 35 =>
                                    if s_axis_tdata /= x"00" then r_is_ping <= '0'; end if; -- Code=0
                                when 36 => r_icmp_csum(15 downto 8) <= s_axis_tdata;
                                when 37 => r_icmp_csum(7 downto 0)  <= s_axis_tdata;

                                -- ARP Target IP (38..41)
                                when 38 =>
                                    if s_axis_tdata /= C_IP_0 then r_is_arp <= '0'; end if;
                                when 39 =>
                                    if s_axis_tdata /= C_IP_1 then r_is_arp <= '0'; end if;
                                when 40 =>
                                    if s_axis_tdata /= C_IP_2 then r_is_arp <= '0'; end if;
                                when 41 =>
                                    if s_axis_tdata /= C_IP_3 then r_is_arp <= '0'; end if;

                                when others =>
                                    null;
                            end case;

                            -- Track frame length / overflow
                            if r_rx_idx < to_unsigned(C_BUF_DEPTH, G_BUF_ADDR_W + 1) then
                                v_rx_len_final := r_rx_idx + 1;
                                r_rx_idx       <= v_rx_len_final;
                            else
                                v_rx_len_final := r_rx_idx;
                                r_rx_ovf       <= '1';
                            end if;

                            -- Decide action at end of received frame
                            if s_axis_tlast = '1' then
                                v_tot_eth_len := ('0' & r_ip_len) + to_unsigned(14, 17);

                                -- Reset RX parser flags for next frame
                                r_rx_idx       <= (others => '0');
                                r_rx_ovf       <= '0';
                                r_dst_bcast_ok <= '1';
                                r_dst_mine_ok  <= '1';
                                r_is_arp       <= '1';
                                r_is_ping      <= '1';

                                if ((r_dst_bcast_ok = '1') or (r_dst_mine_ok = '1')) and (r_rx_ovf = '0') then
                                    -- Note: Byte 41 check applies if tlast happened right at byte 41
                                    if (r_is_arp = '1') and (v_rx_len_final >= to_unsigned(42, G_BUF_ADDR_W + 1)) and
                                       ((v_idx_int /= 41) or (s_axis_tdata = C_IP_3)) then
                                        -- Valid ARP Request for our IP -> launch 42-byte ARP Reply!
                                        r_tx_idx      <= (others => '0');
                                        r_tx_last_idx <= to_unsigned(41, G_BUF_ADDR_W);
                                        r_tx_hdr_byte <= r_arp_sha_0; -- Preload Byte 0
                                        r_tx_use_bram <= '0';
                                        r_tx_tvalid   <= '1';
                                        r_tx_tlast    <= '0';
                                        r_state       <= ST_TX_ARP;

                                    elsif (r_is_ping = '1') and
                                          (r_ip_len >= to_unsigned(28, 16)) and
                                          (v_tot_eth_len <= resize(v_rx_len_final, 17)) and
                                          (v_tot_eth_len <= to_unsigned(C_BUF_DEPTH, 17)) then
                                        -- Valid ICMP Echo Request -> compute reply checksum & transmit!
                                        r_tx_last_idx <= resize(v_tot_eth_len - 1, G_BUF_ADDR_W);
                                        r_state       <= ST_PREP_PING;
                                    end if;
                                end if;
                            end if;
                        end if;

                    ------------------------------------------------------------
                    -- ST_PREP_PING: 1-cycle RFC 1624 ICMP checksum update + preload Byte 0
                    ------------------------------------------------------------
                    when ST_PREP_PING =>
                        -- Changing ICMP Type 0x08 -> 0x00 adds +0x0800 to one's-complement checksum
                        v_csum_sum := ('0' & unsigned(r_icmp_csum)) + to_unsigned(16#0800#, 17);
                        if v_csum_sum(16) = '1' then
                            r_icmp_csum_rep <= std_logic_vector(v_csum_sum(15 downto 0) + 1);
                        else
                            r_icmp_csum_rep <= std_logic_vector(v_csum_sum(15 downto 0));
                        end if;

                        r_tx_idx      <= (others => '0');
                        r_tx_hdr_byte <= r_peer_mac_0; -- Preload Byte 0 (Dest MAC[0])
                        r_tx_use_bram <= '0';
                        r_tx_tvalid   <= '1';
                        r_tx_tlast    <= '0';
                        r_state       <= ST_TX_PING;

                    ------------------------------------------------------------
                    -- ST_TX_ARP: Stream 42-byte ARP Reply to eth_mac_tx
                    ------------------------------------------------------------
                    when ST_TX_ARP =>
                        if m_axis_tready = '1' then
                            if r_tx_tlast = '1' then
                                r_tx_tvalid <= '0';
                                r_tx_tlast  <= '0';
                                r_arp_reply <= '1';
                                r_state     <= ST_RX;
                            else
                                v_next_idx := r_tx_idx + 1;
                                r_tx_idx   <= v_next_idx;
                                if v_next_idx = r_tx_last_idx then
                                    r_tx_tlast <= '1';
                                end if;

                                case to_integer(v_next_idx) is
                                    -- Dest MAC (Sender MAC)
                                    when 0  => r_tx_hdr_byte <= r_arp_sha_0;
                                    when 1  => r_tx_hdr_byte <= r_arp_sha_1;
                                    when 2  => r_tx_hdr_byte <= r_arp_sha_2;
                                    when 3  => r_tx_hdr_byte <= r_arp_sha_3;
                                    when 4  => r_tx_hdr_byte <= r_arp_sha_4;
                                    when 5  => r_tx_hdr_byte <= r_arp_sha_5;
                                    -- Src MAC (FPGA MAC)
                                    when 6  => r_tx_hdr_byte <= C_MAC_0;
                                    when 7  => r_tx_hdr_byte <= C_MAC_1;
                                    when 8  => r_tx_hdr_byte <= C_MAC_2;
                                    when 9  => r_tx_hdr_byte <= C_MAC_3;
                                    when 10 => r_tx_hdr_byte <= C_MAC_4;
                                    when 11 => r_tx_hdr_byte <= C_MAC_5;
                                    -- EtherType = 0x0806 (ARP)
                                    when 12 => r_tx_hdr_byte <= x"08";
                                    when 13 => r_tx_hdr_byte <= x"06";
                                    -- HTYPE=0x0001, PTYPE=0x0800, HLEN=6, PLEN=4, OPER=0x0002 (Reply)
                                    when 14 => r_tx_hdr_byte <= x"00";
                                    when 15 => r_tx_hdr_byte <= x"01";
                                    when 16 => r_tx_hdr_byte <= x"08";
                                    when 17 => r_tx_hdr_byte <= x"00";
                                    when 18 => r_tx_hdr_byte <= x"06";
                                    when 19 => r_tx_hdr_byte <= x"04";
                                    when 20 => r_tx_hdr_byte <= x"00";
                                    when 21 => r_tx_hdr_byte <= x"02";
                                    -- SHA = FPGA MAC
                                    when 22 => r_tx_hdr_byte <= C_MAC_0;
                                    when 23 => r_tx_hdr_byte <= C_MAC_1;
                                    when 24 => r_tx_hdr_byte <= C_MAC_2;
                                    when 25 => r_tx_hdr_byte <= C_MAC_3;
                                    when 26 => r_tx_hdr_byte <= C_MAC_4;
                                    when 27 => r_tx_hdr_byte <= C_MAC_5;
                                    -- SPA = FPGA IP
                                    when 28 => r_tx_hdr_byte <= C_IP_0;
                                    when 29 => r_tx_hdr_byte <= C_IP_1;
                                    when 30 => r_tx_hdr_byte <= C_IP_2;
                                    when 31 => r_tx_hdr_byte <= C_IP_3;
                                    -- THA = Sender MAC
                                    when 32 => r_tx_hdr_byte <= r_arp_sha_0;
                                    when 33 => r_tx_hdr_byte <= r_arp_sha_1;
                                    when 34 => r_tx_hdr_byte <= r_arp_sha_2;
                                    when 35 => r_tx_hdr_byte <= r_arp_sha_3;
                                    when 36 => r_tx_hdr_byte <= r_arp_sha_4;
                                    when 37 => r_tx_hdr_byte <= r_arp_sha_5;
                                    -- TPA = Sender IP
                                    when 38 => r_tx_hdr_byte <= r_arp_spa_0;
                                    when 39 => r_tx_hdr_byte <= r_arp_spa_1;
                                    when 40 => r_tx_hdr_byte <= r_arp_spa_2;
                                    when 41 => r_tx_hdr_byte <= r_arp_spa_3;
                                    when others => r_tx_hdr_byte <= x"00";
                                end case;
                            end if;
                        end if;

                    ------------------------------------------------------------
                    -- ST_TX_PING: Stream ICMP Echo Reply (swapped MAC/IP + BRAM payload)
                    ------------------------------------------------------------
                    when ST_TX_PING =>
                        if m_axis_tready = '1' then
                            if r_tx_tlast = '1' then
                                r_tx_tvalid   <= '0';
                                r_tx_tlast    <= '0';
                                r_tx_use_bram <= '0';
                                r_ping_reply  <= '1';
                                r_state       <= ST_RX;
                            else
                                v_next_idx := r_tx_idx + 1;
                                r_tx_idx   <= v_next_idx;
                                if v_next_idx = r_tx_last_idx then
                                    r_tx_tlast <= '1';
                                end if;

                                v_idx_int := to_integer(v_next_idx);
                                if ((v_idx_int >= 14) and (v_idx_int <= 25)) or (v_idx_int >= 38) then
                                    -- Emit IPv4 header bytes 14..25 & ICMP ID/Seq/Payload directly from BRAM
                                    r_tx_use_bram <= '1';
                                else
                                    r_tx_use_bram <= '0';
                                    case v_idx_int is
                                        -- Dest MAC (Peer MAC)
                                        when 0  => r_tx_hdr_byte <= r_peer_mac_0;
                                        when 1  => r_tx_hdr_byte <= r_peer_mac_1;
                                        when 2  => r_tx_hdr_byte <= r_peer_mac_2;
                                        when 3  => r_tx_hdr_byte <= r_peer_mac_3;
                                        when 4  => r_tx_hdr_byte <= r_peer_mac_4;
                                        when 5  => r_tx_hdr_byte <= r_peer_mac_5;
                                        -- Src MAC (FPGA MAC)
                                        when 6  => r_tx_hdr_byte <= C_MAC_0;
                                        when 7  => r_tx_hdr_byte <= C_MAC_1;
                                        when 8  => r_tx_hdr_byte <= C_MAC_2;
                                        when 9  => r_tx_hdr_byte <= C_MAC_3;
                                        when 10 => r_tx_hdr_byte <= C_MAC_4;
                                        when 11 => r_tx_hdr_byte <= C_MAC_5;
                                        -- EtherType = 0x0800 (IPv4)
                                        when 12 => r_tx_hdr_byte <= x"08";
                                        when 13 => r_tx_hdr_byte <= x"00";
                                        -- Swapped Src IP = FPGA IP
                                        when 26 => r_tx_hdr_byte <= C_IP_0;
                                        when 27 => r_tx_hdr_byte <= C_IP_1;
                                        when 28 => r_tx_hdr_byte <= C_IP_2;
                                        when 29 => r_tx_hdr_byte <= C_IP_3;
                                        -- Swapped Dst IP = Peer IP
                                        when 30 => r_tx_hdr_byte <= r_ip_src_0;
                                        when 31 => r_tx_hdr_byte <= r_ip_src_1;
                                        when 32 => r_tx_hdr_byte <= r_ip_src_2;
                                        when 33 => r_tx_hdr_byte <= r_ip_src_3;
                                        -- ICMP Echo Reply Type=0x00, Code=0x00, Updated Checksum
                                        when 34 => r_tx_hdr_byte <= x"00";
                                        when 35 => r_tx_hdr_byte <= x"00";
                                        when 36 => r_tx_hdr_byte <= r_icmp_csum_rep(15 downto 8);
                                        when 37 => r_tx_hdr_byte <= r_icmp_csum_rep(7 downto 0);
                                        when others => r_tx_hdr_byte <= x"00";
                                    end case;
                                end if;
                            end if;
                        end if;

                end case;
            end if;
        end if;
    end process p_fsm;

    m_axis_tdata  <= r_bram_q when r_tx_use_bram = '1' else r_tx_hdr_byte;
    m_axis_tvalid <= r_tx_tvalid;
    m_axis_tlast  <= r_tx_tlast;
    o_arp_reply   <= r_arp_reply;
    o_ping_reply  <= r_ping_reply;

end architecture rtl;