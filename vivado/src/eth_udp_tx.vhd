--------------------------------------------------------------------------------
-- Module Name : eth_udp_tx
-- Description : High-Speed Hardware IPv4 + UDP Packetizer (RFC 791 / RFC 768).
--               Encapsulates user AXI4-Stream payload bytes into a complete
--               Ethernet + IPv4 + UDP frame with exact pipelined IPv4 Header
--               Checksum calculation (zero BRAMs, zero bubbles, 1 Gbps capable).
--
--               Design rules (Xilinx UG949/UG901):
--                 - Clock-only process sensitivity list
--                 - Active-High synchronous reset
--                 - ZERO variables, ZERO custom functions, ZERO booleans
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eth_udp_tx is
    generic (
        -- FPGA Source MAC Address (Default: 02:00:00:11:22:33)
        G_FPGA_MAC_B0 : integer range 0 to 255 := 16#02#;
        G_FPGA_MAC_B1 : integer range 0 to 255 := 16#00#;
        G_FPGA_MAC_B2 : integer range 0 to 255 := 16#00#;
        G_FPGA_MAC_B3 : integer range 0 to 255 := 16#11#;
        G_FPGA_MAC_B4 : integer range 0 to 255 := 16#22#;
        G_FPGA_MAC_B5 : integer range 0 to 255 := 16#33#;

        -- FPGA Source IPv4 Address (Default: 192.168.1.50)
        G_FPGA_IP_B0  : integer range 0 to 255 := 192;
        G_FPGA_IP_B1  : integer range 0 to 255 := 168;
        G_FPGA_IP_B2  : integer range 0 to 255 := 1;
        G_FPGA_IP_B3  : integer range 0 to 255 := 50
    );
    port (
        i_clk         : in  std_logic;
        i_rst         : in  std_logic;                    -- Active-High synchronous reset

        -- Per-Packet Destination & Length Parameters (sampled when s_udp_tvalid = '1' in ST_IDLE)
        i_dst_mac     : in  std_logic_vector(47 downto 0);
        i_dst_ip      : in  std_logic_vector(31 downto 0);
        i_src_port    : in  std_logic_vector(15 downto 0);
        i_dst_port    : in  std_logic_vector(15 downto 0);
        i_payload_len : in  std_logic_vector(15 downto 0); -- Exact payload bytes (1..1472 standard)

        -- User UDP Payload AXI4-Stream Slave Interface
        s_udp_tdata   : in  std_logic_vector(7 downto 0);
        s_udp_tvalid  : in  std_logic;
        s_udp_tlast   : in  std_logic;
        s_udp_tready  : out std_logic;

        -- Output Complete Ethernet Frame AXI4-Stream Master (to Arbiter / eth_mac_tx)
        m_axis_tdata  : out std_logic_vector(7 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tlast  : out std_logic;
        m_axis_tready : in  std_logic;

        -- Diagnostic Pulse
        o_udp_tx_done : out std_logic                     -- 1-cycle pulse when UDP frame finishes
    );
end entity eth_udp_tx;

architecture rtl of eth_udp_tx is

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

    -- Compile-time pre-sum of constant IPv4 header words:
    --   0x4500 (Ver/IHL/TOS) + 0x4000 (DF Flag) + 0x4011 (TTL=64, UDP) + SrcIP[31:16] + SrcIP[15:0]
    constant C_SRC_IP_HI    : unsigned(19 downto 0) := to_unsigned((G_FPGA_IP_B0 * 256) + G_FPGA_IP_B1, 20);
    constant C_SRC_IP_LO    : unsigned(19 downto 0) := to_unsigned((G_FPGA_IP_B2 * 256) + G_FPGA_IP_B3, 20);
    constant C_IP_CSUM_BASE : unsigned(19 downto 0) :=
        to_unsigned(16#4500#, 20) + to_unsigned(16#4000#, 20) + to_unsigned(16#4011#, 20) +
        C_SRC_IP_HI + C_SRC_IP_LO;

    type t_state is (ST_IDLE, ST_HDR, ST_PAYLOAD);

    signal r_state       : t_state := ST_IDLE;
    signal r_hdr_idx     : unsigned(5 downto 0) := (others => '0');

    -- Latched per-packet header fields
    signal r_dst_mac     : std_logic_vector(47 downto 0) := (others => '0');
    signal r_dst_ip      : std_logic_vector(31 downto 0) := (others => '0');
    signal r_src_port    : std_logic_vector(15 downto 0) := (others => '0');
    signal r_dst_port    : std_logic_vector(15 downto 0) := (others => '0');
    signal r_ip_len      : unsigned(15 downto 0) := (others => '0');
    signal r_udp_len     : unsigned(15 downto 0) := (others => '0');
    signal r_pay_rem     : unsigned(15 downto 0) := (others => '0');
    signal r_ip_id       : unsigned(15 downto 0) := (others => '0');

    -- 6-cycle pipelined IPv4 header checksum accumulator (completes 18 cycles before Byte 24!)
    signal r_csum_step   : unsigned(2 downto 0)  := (others => '0');
    signal r_csum_acc    : unsigned(19 downto 0) := (others => '0');
    signal r_ip_csum     : std_logic_vector(15 downto 0) := (others => '0');

    -- Registered AXI4-Stream master outputs
    signal r_m_tdata     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_m_tvalid    : std_logic := '0';
    signal r_m_tlast     : std_logic := '0';
    signal r_udp_tx_done : std_logic := '0';

    signal s_pay_load    : std_logic;

begin

    -- Accept payload bytes from user during ST_PAYLOAD without bubbles
    s_pay_load   <= '1' when (r_state = ST_PAYLOAD) and (r_m_tlast = '0') and
                             ((r_m_tvalid = '0') or (m_axis_tready = '1')) else '0';
    s_udp_tready <= s_pay_load;

    -- Main IPv4/UDP TX FSM & Pipelined IPv4 Checksum (clock-only sensitivity, zero variables)
    p_udp_tx : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_state       <= ST_IDLE;
                r_hdr_idx     <= (others => '0');
                r_dst_mac     <= (others => '0');
                r_dst_ip      <= (others => '0');
                r_src_port    <= (others => '0');
                r_dst_port    <= (others => '0');
                r_ip_len      <= (others => '0');
                r_udp_len     <= (others => '0');
                r_pay_rem     <= (others => '0');
                r_ip_id       <= (others => '0');
                r_csum_step   <= (others => '0');
                r_csum_acc    <= (others => '0');
                r_ip_csum     <= (others => '0');
                r_m_tdata     <= (others => '0');
                r_m_tvalid    <= '0';
                r_m_tlast     <= '0';
                r_udp_tx_done <= '0';
            else
                r_udp_tx_done <= '0';

                case r_state is

                    when ST_IDLE =>
                        r_m_tvalid <= '0';
                        r_m_tlast  <= '0';

                        if (s_udp_tvalid = '1') and (unsigned(i_payload_len) > to_unsigned(0, 16)) then
                            -- Latch packet metadata
                            r_dst_mac   <= i_dst_mac;
                            r_dst_ip    <= i_dst_ip;
                            r_src_port  <= i_src_port;
                            r_dst_port  <= i_dst_port;
                            r_ip_len    <= unsigned(i_payload_len) + to_unsigned(28, 16);
                            r_udp_len   <= unsigned(i_payload_len) + to_unsigned(8, 16);
                            r_pay_rem   <= unsigned(i_payload_len);
                            r_ip_id     <= r_ip_id + 1;
                            r_csum_step <= (others => '0');

                            -- Preload Ethernet Byte 0 (Dest MAC[47:40])
                            r_m_tdata   <= i_dst_mac(47 downto 40);
                            r_m_tvalid  <= '1';
                            r_m_tlast   <= '0';
                            r_hdr_idx   <= to_unsigned(1, 6);
                            r_state     <= ST_HDR;
                        end if;

                    when ST_HDR =>
                        -- 6-cycle pipelined IPv4 Header Checksum runs independently of m_axis_tready
                        case to_integer(r_csum_step) is
                            when 0 =>
                                r_csum_acc  <= C_IP_CSUM_BASE + ("0000" & r_ip_len);
                                r_csum_step <= to_unsigned(1, 3);
                            when 1 =>
                                r_csum_acc  <= r_csum_acc + ("0000" & r_ip_id);
                                r_csum_step <= to_unsigned(2, 3);
                            when 2 =>
                                r_csum_acc  <= r_csum_acc + ("0000" & unsigned(r_dst_ip(31 downto 16)));
                                r_csum_step <= to_unsigned(3, 3);
                            when 3 =>
                                r_csum_acc  <= r_csum_acc + ("0000" & unsigned(r_dst_ip(15 downto 0)));
                                r_csum_step <= to_unsigned(4, 3);
                            when 4 =>
                                -- Fold upper 4 carry bits into lower 16 bits
                                r_csum_acc  <= ("0000" & r_csum_acc(15 downto 0)) +
                                               (to_unsigned(0, 16) & r_csum_acc(19 downto 16));
                                r_csum_step <= to_unsigned(5, 3);
                            when 5 =>
                                -- Fold any final bit-16 carry and bitwise invert
                                r_ip_csum   <= not std_logic_vector(
                                                   r_csum_acc(15 downto 0) +
                                                   (to_unsigned(0, 15) & r_csum_acc(16))
                                               );
                                r_csum_step <= to_unsigned(6, 3);
                            when others =>
                                null; -- Checksum ready and held steady!
                        end case;

                        -- Stream 42-byte Ethernet + IPv4 + UDP Header
                        if m_axis_tready = '1' then
                            case to_integer(r_hdr_idx) is
                                -- Ethernet Dest MAC (Bytes 1..5)
                                when 1  => r_m_tdata <= r_dst_mac(39 downto 32);
                                when 2  => r_m_tdata <= r_dst_mac(31 downto 24);
                                when 3  => r_m_tdata <= r_dst_mac(23 downto 16);
                                when 4  => r_m_tdata <= r_dst_mac(15 downto 8);
                                when 5  => r_m_tdata <= r_dst_mac(7 downto 0);
                                -- Ethernet Src MAC (Bytes 6..11)
                                when 6  => r_m_tdata <= C_MAC_0;
                                when 7  => r_m_tdata <= C_MAC_1;
                                when 8  => r_m_tdata <= C_MAC_2;
                                when 9  => r_m_tdata <= C_MAC_3;
                                when 10 => r_m_tdata <= C_MAC_4;
                                when 11 => r_m_tdata <= C_MAC_5;
                                -- EtherType = 0x0800 (IPv4)
                                when 12 => r_m_tdata <= x"08";
                                when 13 => r_m_tdata <= x"00";
                                -- IPv4 Header (Bytes 14..33)
                                when 14 => r_m_tdata <= x"45"; -- Ver=4, IHL=5
                                when 15 => r_m_tdata <= x"00"; -- DSCP/ECN=0
                                when 16 => r_m_tdata <= std_logic_vector(r_ip_len(15 downto 8));
                                when 17 => r_m_tdata <= std_logic_vector(r_ip_len(7 downto 0));
                                when 18 => r_m_tdata <= std_logic_vector(r_ip_id(15 downto 8));
                                when 19 => r_m_tdata <= std_logic_vector(r_ip_id(7 downto 0));
                                when 20 => r_m_tdata <= x"40"; -- Don't Fragment
                                when 21 => r_m_tdata <= x"00"; -- Frag Offset=0
                                when 22 => r_m_tdata <= x"40"; -- TTL=64
                                when 23 => r_m_tdata <= x"11"; -- Protocol=UDP
                                when 24 => r_m_tdata <= r_ip_csum(15 downto 8);
                                when 25 => r_m_tdata <= r_ip_csum(7 downto 0);
                                when 26 => r_m_tdata <= C_IP_0;
                                when 27 => r_m_tdata <= C_IP_1;
                                when 28 => r_m_tdata <= C_IP_2;
                                when 29 => r_m_tdata <= C_IP_3;
                                when 30 => r_m_tdata <= r_dst_ip(31 downto 24);
                                when 31 => r_m_tdata <= r_dst_ip(23 downto 16);
                                when 32 => r_m_tdata <= r_dst_ip(15 downto 8);
                                when 33 => r_m_tdata <= r_dst_ip(7 downto 0);
                                -- UDP Header (Bytes 34..41)
                                when 34 => r_m_tdata <= r_src_port(15 downto 8);
                                when 35 => r_m_tdata <= r_src_port(7 downto 0);
                                when 36 => r_m_tdata <= r_dst_port(15 downto 8);
                                when 37 => r_m_tdata <= r_dst_port(7 downto 0);
                                when 38 => r_m_tdata <= std_logic_vector(r_udp_len(15 downto 8));
                                when 39 => r_m_tdata <= std_logic_vector(r_udp_len(7 downto 0));
                                when 40 => r_m_tdata <= x"00"; -- UDP Checksum unused (RFC 768)
                                when 41 => r_m_tdata <= x"00";
                                when others => r_m_tdata <= x"00";
                            end case;

                            if r_hdr_idx = to_unsigned(41, 6) then
                                r_state <= ST_PAYLOAD;
                            else
                                r_hdr_idx <= r_hdr_idx + 1;
                            end if;
                        end if;

                    when ST_PAYLOAD =>
                        if r_m_tlast = '1' then
                            -- Wait for downstream to accept final payload byte
                            if m_axis_tready = '1' then
                                r_m_tvalid    <= '0';
                                r_m_tlast     <= '0';
                                r_udp_tx_done <= '1';
                                r_state       <= ST_IDLE;
                            end if;
                        elsif s_pay_load = '1' then
                            if s_udp_tvalid = '1' then
                                r_m_tdata  <= s_udp_tdata;
                                r_m_tvalid <= '1';
                                if (r_pay_rem = to_unsigned(1, 16)) or (s_udp_tlast = '1') then
                                    r_m_tlast <= '1';
                                    r_pay_rem <= (others => '0');
                                else
                                    r_m_tlast <= '0';
                                    r_pay_rem <= r_pay_rem - 1;
                                end if;
                            else
                                r_m_tvalid <= '0';
                            end if;
                        end if;

                end case;
            end if;
        end if;
    end process p_udp_tx;

    m_axis_tdata  <= r_m_tdata;
    m_axis_tvalid <= r_m_tvalid;
    m_axis_tlast  <= r_m_tlast;
    o_udp_tx_done <= r_udp_tx_done;

end architecture rtl;