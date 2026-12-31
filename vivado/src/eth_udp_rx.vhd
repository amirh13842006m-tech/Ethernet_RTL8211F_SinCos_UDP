--------------------------------------------------------------------------------
-- Module Name : eth_udp_rx
-- Description : Hardware IPv4 + UDP Receiver (RFC 791 / RFC 768).
--               Strips 42-byte Ethernet/IPv4/UDP header AND any trailing
--               Ethernet zero-padding, outputting pure UDP payload on AXI4-Stream.
--               Automatically extracts sender MAC, IPv4, UDP port, and length.
--
--               Design rules (Xilinx UG949/UG901):
--                 - Clock-only process sensitivity list
--                 - Active-High synchronous reset
--                 - ZERO variables, ZERO custom functions, ZERO booleans
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eth_udp_rx is
    generic (
        -- FPGA MAC Address (Default: 02:00:00:11:22:33)
        G_FPGA_MAC_B0 : integer range 0 to 255   := 16#02#;
        G_FPGA_MAC_B1 : integer range 0 to 255   := 16#00#;
        G_FPGA_MAC_B2 : integer range 0 to 255   := 16#00#;
        G_FPGA_MAC_B3 : integer range 0 to 255   := 16#11#;
        G_FPGA_MAC_B4 : integer range 0 to 255   := 16#22#;
        G_FPGA_MAC_B5 : integer range 0 to 255   := 16#33#;

        -- FPGA IPv4 Address (Default: 192.168.1.50)
        G_FPGA_IP_B0  : integer range 0 to 255   := 192;
        G_FPGA_IP_B1  : integer range 0 to 255   := 168;
        G_FPGA_IP_B2  : integer range 0 to 255   := 1;
        G_FPGA_IP_B3  : integer range 0 to 255   := 50;

        -- Target UDP Destination Port (set 0 to accept ANY UDP destination port)
        G_UDP_RX_PORT : integer range 0 to 65535 := 5000;
        G_ALLOW_BCAST : integer range 0 to 1     := 1 -- 1 = Accept broadcast MAC/IP, 0 = Unicast only
    );
    port (
        i_clk          : in  std_logic;
        i_rst          : in  std_logic;                    -- Active-High synchronous reset

        -- Input Ethernet Frame Stream (CRC-verified bytes from eth_axis_async_fifo)
        s_axis_tdata   : in  std_logic_vector(7 downto 0);
        s_axis_tvalid  : in  std_logic;                    -- Feed (fifo_tvalid and fifo_tready) if bus is shared
        s_axis_tlast   : in  std_logic;

        -- Output Pure UDP Payload AXI4-Stream (padding stripped!)
        m_udp_tdata    : out std_logic_vector(7 downto 0);
        m_udp_tvalid   : out std_logic;
        m_udp_tlast    : out std_logic;

        -- Extracted Sender Metadata (valid throughout payload & held until next valid UDP packet)
        o_rx_src_mac   : out std_logic_vector(47 downto 0);
        o_rx_src_ip    : out std_logic_vector(31 downto 0);
        o_rx_src_port  : out std_logic_vector(15 downto 0);
        o_rx_pay_len   : out std_logic_vector(15 downto 0);
        o_udp_rx_done  : out std_logic                     -- 1-cycle pulse on last byte of valid UDP payload
    );
end entity eth_udp_rx;

architecture rtl of eth_udp_rx is

    constant C_MAC_0      : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_MAC_B0, 8));
    constant C_MAC_1      : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_MAC_B1, 8));
    constant C_MAC_2      : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_MAC_B2, 8));
    constant C_MAC_3      : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_MAC_B3, 8));
    constant C_MAC_4      : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_MAC_B4, 8));
    constant C_MAC_5      : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_MAC_B5, 8));

    constant C_IP_0       : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_IP_B0, 8));
    constant C_IP_1       : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_IP_B1, 8));
    constant C_IP_2       : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_IP_B2, 8));
    constant C_IP_3       : std_logic_vector(7 downto 0)  := std_logic_vector(to_unsigned(G_FPGA_IP_B3, 8));

    constant C_RX_PORT_U  : unsigned(15 downto 0)         := to_unsigned(G_UDP_RX_PORT, 16);
    constant C_RX_PORT_HI : std_logic_vector(7 downto 0)  := std_logic_vector(C_RX_PORT_U(15 downto 8));
    constant C_RX_PORT_LO : std_logic_vector(7 downto 0)  := std_logic_vector(C_RX_PORT_U(7 downto 0));
    constant C_BCAST_VEC  : unsigned(0 downto 0)          := to_unsigned(G_ALLOW_BCAST, 1);
    constant C_ALLOW_BC   : std_logic                     := C_BCAST_VEC(0);

    signal r_rx_idx       : unsigned(11 downto 0)         := (others => '0');
    signal r_dst_mine_ok  : std_logic                     := '1';
    signal r_dst_bcast_ok : std_logic                     := '1';
    signal r_ip_mine_ok   : std_logic                     := '1';
    signal r_ip_bcast_ok  : std_logic                     := '1';
    signal r_hdr_ok       : std_logic                     := '1';
    signal r_pkt_valid    : std_logic                     := '0';

    -- Temporary capture registers during header parsing
    signal r_cap_mac      : std_logic_vector(47 downto 0) := (others => '0');
    signal r_cap_ip       : std_logic_vector(31 downto 0) := (others => '0');
    signal r_cap_port     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_udp_len      : unsigned(15 downto 0)         := (others => '0');
    signal r_pay_rem      : unsigned(15 downto 0)         := (others => '0');

    -- Latched valid packet metadata outputs
    signal r_out_mac      : std_logic_vector(47 downto 0) := (others => '0');
    signal r_out_ip       : std_logic_vector(31 downto 0) := (others => '0');
    signal r_out_port     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_out_pay_len  : std_logic_vector(15 downto 0) := (others => '0');

    -- Registered AXI4-Stream payload outputs
    signal r_m_tdata      : std_logic_vector(7 downto 0)  := (others => '0');
    signal r_m_tvalid     : std_logic                     := '0';
    signal r_m_tlast      : std_logic                     := '0';
    signal r_udp_rx_done  : std_logic                     := '0';

begin

    -- Main IPv4/UDP RX parser (clock-only sensitivity, zero variables)
    p_udp_rx : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_rx_idx       <= (others => '0');
                r_dst_mine_ok  <= '1';
                r_dst_bcast_ok <= '1';
                r_ip_mine_ok   <= '1';
                r_ip_bcast_ok  <= '1';
                r_hdr_ok       <= '1';
                r_pkt_valid    <= '0';
                r_cap_mac      <= (others => '0');
                r_cap_ip       <= (others => '0');
                r_cap_port     <= (others => '0');
                r_udp_len      <= (others => '0');
                r_pay_rem      <= (others => '0');
                r_out_mac      <= (others => '0');
                r_out_ip       <= (others => '0');
                r_out_port     <= (others => '0');
                r_out_pay_len  <= (others => '0');
                r_m_tdata      <= (others => '0');
                r_m_tvalid     <= '0';
                r_m_tlast      <= '0';
                r_udp_rx_done  <= '0';
            else
                -- Default 1-cycle strobes
                r_m_tvalid    <= '0';
                r_m_tlast     <= '0';
                r_udp_rx_done <= '0';

                if s_axis_tvalid = '1' then
                    case to_integer(r_rx_idx) is
                        -- Ethernet Destination MAC (Bytes 0..5)
                        when 0 =>
                            if s_axis_tdata /= C_MAC_0 then r_dst_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"   then r_dst_bcast_ok <= '0'; end if;
                        when 1 =>
                            if s_axis_tdata /= C_MAC_1 then r_dst_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"   then r_dst_bcast_ok <= '0'; end if;
                        when 2 =>
                            if s_axis_tdata /= C_MAC_2 then r_dst_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"   then r_dst_bcast_ok <= '0'; end if;
                        when 3 =>
                            if s_axis_tdata /= C_MAC_3 then r_dst_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"   then r_dst_bcast_ok <= '0'; end if;
                        when 4 =>
                            if s_axis_tdata /= C_MAC_4 then r_dst_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"   then r_dst_bcast_ok <= '0'; end if;
                        when 5 =>
                            if s_axis_tdata /= C_MAC_5 then r_dst_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"   then r_dst_bcast_ok <= '0'; end if;

                        -- Ethernet Source MAC (Bytes 6..11)
                        when 6  => r_cap_mac(47 downto 40) <= s_axis_tdata;
                        when 7  => r_cap_mac(39 downto 32) <= s_axis_tdata;
                        when 8  => r_cap_mac(31 downto 24) <= s_axis_tdata;
                        when 9  => r_cap_mac(23 downto 16) <= s_axis_tdata;
                        when 10 => r_cap_mac(15 downto 8)  <= s_axis_tdata;
                        when 11 => r_cap_mac(7 downto 0)   <= s_axis_tdata;

                        -- EtherType = 0x0800 (IPv4)
                        when 12 =>
                            if s_axis_tdata /= x"08" then r_hdr_ok <= '0'; end if;
                        when 13 =>
                            if s_axis_tdata /= x"00" then r_hdr_ok <= '0'; end if;

                        -- IPv4 Header: Ver=4, IHL=5 (0x45), unfragmented, Protocol=0x11 (UDP)
                        when 14 =>
                            if s_axis_tdata /= x"45" then r_hdr_ok <= '0'; end if;
                        when 20 =>
                            if (s_axis_tdata and x"3F") /= x"00" then r_hdr_ok <= '0'; end if;
                        when 21 =>
                            if s_axis_tdata /= x"00" then r_hdr_ok <= '0'; end if;
                        when 23 =>
                            if s_axis_tdata /= x"11" then r_hdr_ok <= '0'; end if;

                        -- IPv4 Source IP (Bytes 26..29)
                        when 26 => r_cap_ip(31 downto 24) <= s_axis_tdata;
                        when 27 => r_cap_ip(23 downto 16) <= s_axis_tdata;
                        when 28 => r_cap_ip(15 downto 8)  <= s_axis_tdata;
                        when 29 => r_cap_ip(7 downto 0)   <= s_axis_tdata;

                        -- IPv4 Destination IP (Bytes 30..33)
                        when 30 =>
                            if s_axis_tdata /= C_IP_0 then r_ip_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"  then r_ip_bcast_ok <= '0'; end if;
                        when 31 =>
                            if s_axis_tdata /= C_IP_1 then r_ip_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"  then r_ip_bcast_ok <= '0'; end if;
                        when 32 =>
                            if s_axis_tdata /= C_IP_2 then r_ip_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"  then r_ip_bcast_ok <= '0'; end if;
                        when 33 =>
                            if s_axis_tdata /= C_IP_3 then r_ip_mine_ok  <= '0'; end if;
                            if s_axis_tdata /= x"FF"  then r_ip_bcast_ok <= '0'; end if;

                        -- UDP Source Port (Bytes 34..35)
                        when 34 => r_cap_port(15 downto 8) <= s_axis_tdata;
                        when 35 => r_cap_port(7 downto 0)  <= s_axis_tdata;

                        -- UDP Destination Port (Bytes 36..37; G_UDP_RX_PORT = 0 accepts all)
                        when 36 =>
                            if (G_UDP_RX_PORT /= 0) and (s_axis_tdata /= C_RX_PORT_HI) then
                                r_hdr_ok <= '0';
                            end if;
                        when 37 =>
                            if (G_UDP_RX_PORT /= 0) and (s_axis_tdata /= C_RX_PORT_LO) then
                                r_hdr_ok <= '0';
                            end if;

                        -- UDP Length (Bytes 38..39)
                        when 38 => r_udp_len(15 downto 8) <= unsigned(s_axis_tdata);
                        when 39 => r_udp_len(7 downto 0)  <= unsigned(s_axis_tdata);

                        -- UDP Checksum MSB (Byte 40): Evaluate header validity & payload length
                        when 40 =>
                            if (r_hdr_ok = '1') and
                               ((r_dst_mine_ok = '1') or ((C_ALLOW_BC = '1') and (r_dst_bcast_ok = '1'))) and
                               ((r_ip_mine_ok = '1')  or ((C_ALLOW_BC = '1') and (r_ip_bcast_ok = '1'))) and
                               (r_udp_len >= to_unsigned(9, 16)) then
                                r_pkt_valid <= '1';
                                r_pay_rem   <= r_udp_len - to_unsigned(8, 16);
                            else
                                r_pkt_valid <= '0';
                                r_pay_rem   <= (others => '0');
                            end if;

                        -- UDP Checksum LSB (Byte 41): Publish sender metadata before Byte 42
                        when 41 =>
                            if r_pkt_valid = '1' then
                                r_out_mac     <= r_cap_mac;
                                r_out_ip      <= r_cap_ip;
                                r_out_port    <= r_cap_port;
                                r_out_pay_len <= std_logic_vector(r_pay_rem);
                            end if;

                        -- UDP Payload (Bytes 42 .. end; trailing Ethernet padding is automatically ignored!)
                        when others =>
                            if (r_rx_idx >= to_unsigned(42, 12)) and (r_pkt_valid = '1') and (r_pay_rem > to_unsigned(0, 16)) then
                                r_m_tdata  <= s_axis_tdata;
                                r_m_tvalid <= '1';
                                if (r_pay_rem = to_unsigned(1, 16)) or (s_axis_tlast = '1') then
                                    r_m_tlast     <= '1';
                                    r_pay_rem     <= (others => '0');
                                    r_udp_rx_done <= '1';
                                else
                                    r_m_tlast <= '0';
                                    r_pay_rem <= r_pay_rem - 1;
                                end if;
                            end if;
                    end case;

                    -- Advance byte index or reset cleanly at end of Ethernet frame
                    if s_axis_tlast = '1' then
                        r_rx_idx       <= (others => '0');
                        r_dst_mine_ok  <= '1';
                        r_dst_bcast_ok <= '1';
                        r_ip_mine_ok   <= '1';
                        r_ip_bcast_ok  <= '1';
                        r_hdr_ok       <= '1';
                        r_pkt_valid    <= '0';
                        r_pay_rem      <= (others => '0');
                    elsif r_rx_idx < to_unsigned(4095, 12) then
                        r_rx_idx <= r_rx_idx + 1;
                    end if;
                end if;
            end if;
        end if;
    end process p_udp_rx;

    m_udp_tdata   <= r_m_tdata;
    m_udp_tvalid  <= r_m_tvalid;
    m_udp_tlast   <= r_m_tlast;
    o_rx_src_mac  <= r_out_mac;
    o_rx_src_ip   <= r_out_ip;
    o_rx_src_port <= r_out_port;
    o_rx_pay_len  <= r_out_pay_len;
    o_udp_rx_done <= r_udp_rx_done;

end architecture rtl;