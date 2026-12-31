--------------------------------------------------------------------------------
-- Module Name : tb_eth_sincos_udp
-- Description : Comprehensive Self-Checking End-to-End Testbench for
--               eth_sincos_udp_app integrated with the complete Ethernet +
--               Async CDC + ARP/Ping + UDP RX/TX + TX Arbiter + MAC stack.
--
--               Verifies:
--                 1) Silent idle before Start command
--                 2) Strict rejection of malformed / wrong-length commands
--                 3) Positive step (+16384 = fs/4): exact 8+6*K framing,
--                    Little-Endian uint16 K, 0xCC/0xDD separators, 0xABCD LE
--                    MID_MARKER, 0xCDEF LE END_MARKER, 0xBB footer, valid
--                    IPv4 checksum & IEEE 802.3 CRC-32, exact Q1.15 Sin/Cos
--                    values, AND phase continuity across consecutive packets!
--                 4) Dynamic frequency change to Negative step (-1234):
--                    verifies negative phase progression & Q1.15 accuracy!
--                 5) Extreme step (-32767): verifies boundary int16 handling!
--                 6) Stop command (0xCD): clean termination with zero underrun!
--                 7) ARP coexistence + clean Restart after Stop (phase resets to 0)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity tb_eth_sincos_udp is
end entity tb_eth_sincos_udp;

architecture sim of tb_eth_sincos_udp is

    constant C_TX_CLK_PERIOD : time    := 8000 ps; -- 125.00 MHz
    constant C_RX_CLK_PERIOD : time    := 8100 ps; -- 123.46 MHz (Async CDC stress)
    constant C_K             : integer := 10;      -- 10 Sin + 10 Cos samples/packet
    constant C_PAY_LEN       : integer := 8 + 6 * C_K; -- 68 bytes
    constant C_ETH_LEN       : integer := 42 + C_PAY_LEN; -- 110 bytes

    type t_byte_arr is array (natural range <>) of std_logic_vector(7 downto 0);

    -- Real 42-byte ARP Request (PC 192.168.1.10 -> FPGA 192.168.1.50)
    constant C_ARP_REQ : t_byte_arr(0 to 41) := (
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"30", x"C5", x"99", x"50", x"AF", x"18",
        x"08", x"06",
        x"00", x"01", x"08", x"00", x"06", x"04",
        x"00", x"01",
        x"30", x"C5", x"99", x"50", x"AF", x"18",
        x"C0", x"A8", x"01", x"0A",
        x"00", x"00", x"00", x"00", x"00", x"00",
        x"C0", x"A8", x"01", x"32"
    );

    signal s_sim_done      : std_logic := '0';
    signal s_tx_clk        : std_logic := '0';
    signal s_rx_clk        : std_logic := '0';
    signal s_tx_rst        : std_logic := '1';
    signal s_rx_rst        : std_logic := '1';

    -- Simulated PC TX (Src MAC 30:C5:99:50:AF:18, Src IP 192.168.1.10, Local Bind Port 5001)
    signal s_pc_sel_arp    : std_logic := '0';
    signal s_pc_dst_port   : std_logic_vector(15 downto 0) := x"1388"; -- 5000
    signal s_pc_pay_len    : std_logic_vector(15 downto 0) := x"0005"; -- 5 bytes
    signal s_pc_udp_tdata  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_pc_udp_tvalid : std_logic := '0';
    signal s_pc_udp_tlast  : std_logic := '0';
    signal s_pc_udp_tready : std_logic;

    signal s_pc_udp_eth_d  : std_logic_vector(7 downto 0);
    signal s_pc_udp_eth_v  : std_logic;
    signal s_pc_udp_eth_l  : std_logic;
    signal s_pc_udp_eth_r  : std_logic;

    signal s_pc_arp_d      : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pc_arp_v      : std_logic := '0';
    signal s_pc_arp_l      : std_logic := '0';

    signal s_pc_mac_in_d   : std_logic_vector(7 downto 0);
    signal s_pc_mac_in_v   : std_logic;
    signal s_pc_mac_in_l   : std_logic;
    signal s_pc_mac_in_r   : std_logic;

    signal s_pc_wire_en    : std_logic;
    signal s_pc_wire_er    : std_logic;
    signal s_pc_wire_d     : std_logic_vector(7 downto 0);

    -- DUT Ethernet + UDP Core Internals (identical to rtl8211f_udp_core)
    signal s_dut_rx_d      : std_logic_vector(7 downto 0);
    signal s_dut_rx_v      : std_logic;
    signal s_dut_rx_l      : std_logic;
    signal s_dut_rx_u      : std_logic;

    signal s_fifo_d        : std_logic_vector(7 downto 0);
    signal s_fifo_v        : std_logic;
    signal s_fifo_l        : std_logic;
    signal s_fifo_r        : std_logic;
    signal s_rx_bus_fire   : std_logic;

    signal s_arp_tx_d      : std_logic_vector(7 downto 0);
    signal s_arp_tx_v      : std_logic;
    signal s_arp_tx_l      : std_logic;
    signal s_arp_tx_r      : std_logic;

    signal s_udp_rx_d      : std_logic_vector(7 downto 0);
    signal s_udp_rx_v      : std_logic;
    signal s_udp_rx_l      : std_logic;
    signal s_udp_src_mac   : std_logic_vector(47 downto 0);
    signal s_udp_src_ip    : std_logic_vector(31 downto 0);
    signal s_udp_src_port  : std_logic_vector(15 downto 0);

    -- Application <-> UDP TX
    signal s_app_dst_mac   : std_logic_vector(47 downto 0);
    signal s_app_dst_ip    : std_logic_vector(31 downto 0);
    signal s_app_src_port  : std_logic_vector(15 downto 0);
    signal s_app_dst_port  : std_logic_vector(15 downto 0);
    signal s_app_pay_len   : std_logic_vector(15 downto 0);
    signal s_app_tx_d      : std_logic_vector(7 downto 0);
    signal s_app_tx_v      : std_logic;
    signal s_app_tx_l      : std_logic;
    signal s_app_tx_r      : std_logic;
    signal s_udp_tx_done   : std_logic;

    signal s_app_run_en    : std_logic;
    signal s_app_freq_step : signed(15 downto 0);
    signal s_app_cmd_valid : std_logic;
    signal s_app_cmd_err   : std_logic;

    signal s_udp_tx_d      : std_logic_vector(7 downto 0);
    signal s_udp_tx_v      : std_logic;
    signal s_udp_tx_l      : std_logic;
    signal s_udp_tx_r      : std_logic;

    signal s_arb_d         : std_logic_vector(7 downto 0);
    signal s_arb_v         : std_logic;
    signal s_arb_l         : std_logic;
    signal s_arb_r         : std_logic;

    signal s_dut_wire_en   : std_logic;
    signal s_dut_wire_er   : std_logic;
    signal s_dut_wire_d    : std_logic_vector(7 downto 0);
    signal s_tx_underrun   : std_logic;
    signal s_underrun_lat  : std_logic := '0';
    signal s_slow_mode     : std_logic := '0'; -- '1' simulates 100M/slow tready backpressure
    signal s_mac_tx_en_stb : std_logic := '1';
    signal s_slow_cnt      : unsigned(3 downto 0) := (others => '0');

    -- PC RX Verification MAC
    signal s_pc_rx_d       : std_logic_vector(7 downto 0);
    signal s_pc_rx_v       : std_logic;
    signal s_pc_rx_l       : std_logic;
    signal s_pc_rx_u       : std_logic;

    -- Scoreboard Frame Capture (stores latest complete frame; up to 1600B)
    signal s_cap_clr       : std_logic := '0';
    signal s_cap_done      : std_logic := '0';
    signal s_cap_cnt       : integer   := 0;
    signal s_cap_tuser     : std_logic := '0';
    signal s_cap_buf       : t_byte_arr(0 to 1599) := (others => (others => '0'));
    signal s_cap_idx       : integer   := 0;

begin

    p_tx_clk : process
    begin
        while s_sim_done = '0' loop
            s_tx_clk <= '0'; wait for C_TX_CLK_PERIOD / 2;
            s_tx_clk <= '1'; wait for C_TX_CLK_PERIOD / 2;
        end loop;
        wait;
    end process p_tx_clk;

    p_rx_clk : process
    begin
        while s_sim_done = '0' loop
            s_rx_clk <= '0'; wait for C_RX_CLK_PERIOD / 2;
            s_rx_clk <= '1'; wait for C_RX_CLK_PERIOD / 2;
        end loop;
        wait;
    end process p_rx_clk;

    -- Monitor TX underrun & generate optional 100 Mbps backpressure strobe (1-in-10 clocks)
    p_mon_underrun : process(s_tx_clk)
    begin
        if rising_edge(s_tx_clk) then
            if s_tx_rst = '1' then
                s_underrun_lat <= '0';
                s_slow_cnt     <= (others => '0');
            else
                if s_tx_underrun = '1' then
                    s_underrun_lat <= '1';
                end if;
                if s_slow_cnt = to_unsigned(9, 4) then
                    s_slow_cnt <= (others => '0');
                else
                    s_slow_cnt <= s_slow_cnt + 1;
                end if;
            end if;
        end if;
    end process p_mon_underrun;

    s_mac_tx_en_stb <= '1' when (s_slow_mode = '0') or (s_slow_cnt = to_unsigned(0, 4)) else '0';

    ----------------------------------------------------------------------------
    -- Simulated PC UDP Sender (Src Port = 5001 = 0x1389 -> FPGA Port 5000)
    ----------------------------------------------------------------------------
    u_pc_udp_tx : entity work.eth_udp_tx
        generic map (
            G_FPGA_MAC_B0 => 16#30#, G_FPGA_MAC_B1 => 16#C5#, G_FPGA_MAC_B2 => 16#99#,
            G_FPGA_MAC_B3 => 16#50#, G_FPGA_MAC_B4 => 16#AF#, G_FPGA_MAC_B5 => 16#18#,
            G_FPGA_IP_B0  => 192,    G_FPGA_IP_B1  => 168,    G_FPGA_IP_B2  => 1, G_FPGA_IP_B3 => 10
        )
        port map (
            i_clk         => s_rx_clk,
            i_rst         => s_rx_rst,
            i_dst_mac     => x"020000112233",
            i_dst_ip      => x"C0A80132",
            i_src_port    => x"1389", -- PC Local Bind Port = 5001
            i_dst_port    => s_pc_dst_port,
            i_payload_len => s_pc_pay_len,
            s_udp_tdata   => s_pc_udp_tdata,
            s_udp_tvalid  => s_pc_udp_tvalid,
            s_udp_tlast   => s_pc_udp_tlast,
            s_udp_tready  => s_pc_udp_tready,
            m_axis_tdata  => s_pc_udp_eth_d,
            m_axis_tvalid => s_pc_udp_eth_v,
            m_axis_tlast  => s_pc_udp_eth_l,
            m_axis_tready => s_pc_udp_eth_r,
            o_udp_tx_done => open
        );

    s_pc_mac_in_d  <= s_pc_arp_d    when s_pc_sel_arp = '1' else s_pc_udp_eth_d;
    s_pc_mac_in_v  <= s_pc_arp_v    when s_pc_sel_arp = '1' else s_pc_udp_eth_v;
    s_pc_mac_in_l  <= s_pc_arp_l    when s_pc_sel_arp = '1' else s_pc_udp_eth_l;
    s_pc_udp_eth_r <= s_pc_mac_in_r when s_pc_sel_arp = '0' else '0';

    u_pc_tx_mac : entity work.eth_mac_tx
        port map (
            i_tx_clk => s_rx_clk, i_tx_rst => s_rx_rst,
            s_axis_tdata => s_pc_mac_in_d, s_axis_tvalid => s_pc_mac_in_v,
            s_axis_tlast => s_pc_mac_in_l, s_axis_tready => s_pc_mac_in_r,
            i_mac_tx_en => '1', o_tx_en => s_pc_wire_en, o_tx_er => s_pc_wire_er, o_tx_data => s_pc_wire_d,
            o_tx_pkt_done => open, o_tx_underrun => open
        );

    ----------------------------------------------------------------------------
    -- DUT: Full Ethernet/UDP Stack + eth_sincos_udp_app
    ----------------------------------------------------------------------------
    u_dut_rx_mac : entity work.eth_mac_rx
        port map (
            i_rx_clk => s_rx_clk, i_rx_rst => s_rx_rst,
            i_rx_dv => s_pc_wire_en, i_rx_en => s_pc_wire_en, i_rx_er => s_pc_wire_er, i_rx_data => s_pc_wire_d,
            m_axis_tdata => s_dut_rx_d, m_axis_tvalid => s_dut_rx_v,
            m_axis_tlast => s_dut_rx_l, m_axis_tuser => s_dut_rx_u,
            o_rx_pkt_good => open, o_rx_pkt_bad => open
        );

    u_dut_cdc_fifo : entity work.eth_axis_async_fifo
        port map (
            i_wr_clk => s_rx_clk, i_wr_rst => s_rx_rst,
            s_axis_tdata => s_dut_rx_d, s_axis_tvalid => s_dut_rx_v,
            s_axis_tlast => s_dut_rx_l, s_axis_tuser => s_dut_rx_u,
            o_wr_drop_ovf => open,
            i_rd_clk => s_tx_clk, i_rd_rst => s_tx_rst,
            m_axis_tdata => s_fifo_d, m_axis_tvalid => s_fifo_v,
            m_axis_tlast => s_fifo_l, m_axis_tready => s_fifo_r
        );

    s_rx_bus_fire <= s_fifo_v and s_fifo_r;

    u_dut_arp_ping : entity work.eth_arp_ping_responder
        port map (
            i_clk => s_tx_clk, i_rst => s_tx_rst,
            s_axis_tdata => s_fifo_d, s_axis_tvalid => s_fifo_v,
            s_axis_tlast => s_fifo_l, s_axis_tready => s_fifo_r,
            m_axis_tdata => s_arp_tx_d, m_axis_tvalid => s_arp_tx_v,
            m_axis_tlast => s_arp_tx_l, m_axis_tready => s_arp_tx_r,
            o_arp_reply => open, o_ping_reply => open
        );

    u_dut_udp_rx : entity work.eth_udp_rx
        generic map (
            G_UDP_RX_PORT => 5000
        )
        port map (
            i_clk => s_tx_clk, i_rst => s_tx_rst,
            s_axis_tdata => s_fifo_d, s_axis_tvalid => s_rx_bus_fire, s_axis_tlast => s_fifo_l,
            m_udp_tdata => s_udp_rx_d, m_udp_tvalid => s_udp_rx_v, m_udp_tlast => s_udp_rx_l,
            o_rx_src_mac => s_udp_src_mac, o_rx_src_ip => s_udp_src_ip,
            o_rx_src_port => s_udp_src_port, o_rx_pay_len => open,
            o_udp_rx_done => open
        );

    -- DUT Application Under Test (K=10 samples/pkt, 400-clock period for fast simulation)
    u_dut_app : entity work.eth_sincos_udp_app
        generic map (
            G_SAMPLES_PER_PKT => C_K,
            G_PKT_PERIOD_CLKS => 400,
            G_MID_MARKER_B0   => 16#CD#,
            G_MID_MARKER_B1   => 16#AB#,
            G_END_MARKER_B0   => 16#EF#,
            G_END_MARKER_B1   => 16#CD#,
            G_UDP_SRC_PORT    => 5000,
            G_USE_FIXED_PORT  => 0,
            G_FIXED_DST_PORT  => 5001
        )
        port map (
            i_clk           => s_tx_clk,
            i_rst           => s_tx_rst,
            s_udp_rx_tdata  => s_udp_rx_d,
            s_udp_rx_tvalid => s_udp_rx_v,
            s_udp_rx_tlast  => s_udp_rx_l,
            i_rx_src_mac    => s_udp_src_mac,
            i_rx_src_ip     => s_udp_src_ip,
            i_rx_src_port   => s_udp_src_port,
            o_tx_dst_mac    => s_app_dst_mac,
            o_tx_dst_ip     => s_app_dst_ip,
            o_tx_src_port   => s_app_src_port,
            o_tx_dst_port   => s_app_dst_port,
            o_tx_pay_len    => s_app_pay_len,
            m_udp_tx_tdata  => s_app_tx_d,
            m_udp_tx_tvalid => s_app_tx_v,
            m_udp_tx_tlast  => s_app_tx_l,
            m_udp_tx_tready => s_app_tx_r,
            i_udp_tx_done   => s_udp_tx_done,
            o_run_en        => s_app_run_en,
            o_freq_step     => s_app_freq_step,
            o_cmd_valid     => s_app_cmd_valid,
            o_cmd_err       => s_app_cmd_err
        );

    u_dut_udp_tx : entity work.eth_udp_tx
        port map (
            i_clk         => s_tx_clk,
            i_rst         => s_tx_rst,
            i_dst_mac     => s_app_dst_mac,
            i_dst_ip      => s_app_dst_ip,
            i_src_port    => s_app_src_port,
            i_dst_port    => s_app_dst_port,
            i_payload_len => s_app_pay_len,
            s_udp_tdata   => s_app_tx_d,
            s_udp_tvalid  => s_app_tx_v,
            s_udp_tlast   => s_app_tx_l,
            s_udp_tready  => s_app_tx_r,
            m_axis_tdata  => s_udp_tx_d,
            m_axis_tvalid => s_udp_tx_v,
            m_axis_tlast  => s_udp_tx_l,
            m_axis_tready => s_udp_tx_r,
            o_udp_tx_done => s_udp_tx_done
        );

    u_dut_arb : entity work.eth_axis_tx_arbiter
        port map (
            i_clk => s_tx_clk, i_rst => s_tx_rst,
            s0_axis_tdata => s_arp_tx_d, s0_axis_tvalid => s_arp_tx_v,
            s0_axis_tlast => s_arp_tx_l, s0_axis_tready => s_arp_tx_r,
            s1_axis_tdata => s_udp_tx_d, s1_axis_tvalid => s_udp_tx_v,
            s1_axis_tlast => s_udp_tx_l, s1_axis_tready => s_udp_tx_r,
            m_axis_tdata => s_arb_d, m_axis_tvalid => s_arb_v,
            m_axis_tlast => s_arb_l, m_axis_tready => s_arb_r
        );

    u_dut_tx_mac : entity work.eth_mac_tx
        port map (
            i_tx_clk => s_tx_clk, i_tx_rst => s_tx_rst,
            s_axis_tdata => s_arb_d, s_axis_tvalid => s_arb_v,
            s_axis_tlast => s_arb_l, s_axis_tready => s_arb_r,
            i_mac_tx_en => s_mac_tx_en_stb, o_tx_en => s_dut_wire_en, o_tx_er => s_dut_wire_er, o_tx_data => s_dut_wire_d,
            o_tx_pkt_done => open, o_tx_underrun => s_tx_underrun
        );

    -- PC RX Verification MAC (sampled on same byte-rate strobe s_mac_tx_en_stb)
    u_pc_rx_mac : entity work.eth_mac_rx
        port map (
            i_rx_clk => s_tx_clk, i_rx_rst => s_tx_rst,
            i_rx_dv => s_dut_wire_en, i_rx_en => s_mac_tx_en_stb, i_rx_er => s_dut_wire_er, i_rx_data => s_dut_wire_d,
            m_axis_tdata => s_pc_rx_d, m_axis_tvalid => s_pc_rx_v,
            m_axis_tlast => s_pc_rx_l, m_axis_tuser => s_pc_rx_u,
            o_rx_pkt_good => open, o_rx_pkt_bad => open
        );

    -- Scoreboard capture: captures one full Ethernet frame until cleared by s_cap_clr
    p_cap : process(s_tx_clk)
    begin
        if rising_edge(s_tx_clk) then
            if (s_tx_rst = '1') or (s_cap_clr = '1') then
                s_cap_idx   <= 0;
                s_cap_cnt   <= 0;
                s_cap_done  <= '0';
                s_cap_tuser <= '0';
            elsif (s_cap_done = '0') and (s_pc_rx_v = '1') then
                if s_cap_idx < 1600 then
                    s_cap_buf(s_cap_idx) <= s_pc_rx_d;
                end if;
                if s_pc_rx_l = '1' then
                    s_cap_cnt   <= s_cap_idx + 1;
                    s_cap_idx   <= 0;
                    s_cap_tuser <= s_pc_rx_u;
                    s_cap_done  <= '1';
                else
                    s_cap_idx <= s_cap_idx + 1;
                end if;
            end if;
        end if;
    end process p_cap;

    ----------------------------------------------------------------------------
    -- Automated Protocol & Waveform Verification Process
    ----------------------------------------------------------------------------
    p_stim : process

        procedure send_udp_bytes(constant payload : in t_byte_arr) is
        begin
            s_pc_sel_arp  <= '0';
            s_pc_dst_port <= x"1388"; -- 5000
            s_pc_pay_len  <= std_logic_vector(to_unsigned(payload'length, 16));
            for i in payload'range loop
                s_pc_udp_tvalid <= '1';
                s_pc_udp_tdata  <= payload(i);
                if i = payload'right then
                    s_pc_udp_tlast <= '1';
                else
                    s_pc_udp_tlast <= '0';
                end if;
                loop
                    wait until rising_edge(s_rx_clk);
                    exit when s_pc_udp_tready = '1';
                end loop;
            end loop;
            s_pc_udp_tvalid <= '0';
            s_pc_udp_tlast  <= '0';
        end procedure send_udp_bytes;

        procedure send_cmd(constant cmd_byte : in std_logic_vector(7 downto 0);
                           constant step_val : in integer) is
            variable v_step_s16 : signed(15 downto 0);
            variable v_pkt      : t_byte_arr(0 to 4);
        begin
            v_step_s16 := to_signed(step_val, 16);
            v_pkt(0)   := x"AA";
            v_pkt(1)   := cmd_byte;
            v_pkt(2)   := std_logic_vector(v_step_s16(7 downto 0));  -- Little-Endian LSB
            v_pkt(3)   := std_logic_vector(v_step_s16(15 downto 8)); -- Little-Endian MSB
            v_pkt(4)   := x"BB";
            send_udp_bytes(v_pkt);
        end procedure send_cmd;

        -- Strictly validates an entire Ethernet + IPv4 + UDP + Framed Sin/Cos packet
        -- using EXACT Python-GUI offset rules (NO blind scanning!)
        procedure verify_sincos_packet(
            constant start_phase : in integer;
            constant step_val    : in integer;
            constant label_str   : in string
        ) is
            variable v_ip_sum    : unsigned(19 downto 0);
            variable v_k_rx      : integer;
            variable v_off       : integer;
            variable v_phase     : integer;
            variable v_sin_s16   : integer;
            variable v_cos_s16   : integer;
            variable v_ref_sin   : integer;
            variable v_ref_cos   : integer;
            variable v_sin_vec   : std_logic_vector(15 downto 0);
            variable v_cos_vec   : std_logic_vector(15 downto 0);
        begin
            -- 1) Ethernet CRC-32 and exact frame length
            assert s_cap_done = '1' and s_cap_tuser = '0' and s_cap_cnt = C_ETH_LEN
                report "FAIL [" & label_str & "]: Bad CRC or wrong Eth len! cnt=" &
                       integer'image(s_cap_cnt) & " expected=" & integer'image(C_ETH_LEN)
                severity failure;

            -- 2) IPv4 header checksum (must fold to 0xFFFF)
            v_ip_sum := (others => '0');
            for w in 0 to 9 loop
                v_ip_sum := v_ip_sum + (to_unsigned(0, 4) & unsigned(s_cap_buf(14 + w*2)) & unsigned(s_cap_buf(15 + w*2)));
            end loop;
            v_ip_sum := resize(v_ip_sum(15 downto 0), 20) + resize(v_ip_sum(19 downto 16), 20);
            v_ip_sum := resize(v_ip_sum(15 downto 0), 20) + (to_unsigned(0, 19) & v_ip_sum(16));
            assert v_ip_sum(15 downto 0) = x"FFFF"
                report "FAIL [" & label_str & "]: IPv4 Header Checksum INVALID!" severity failure;

            -- 3) UDP Header Ports & Length (Src=5000=0x1388, Dst=5001=0x1389, Len=8+68=76=0x004C)
            assert s_cap_buf(34) = x"13" and s_cap_buf(35) = x"88" and
                   s_cap_buf(36) = x"13" and s_cap_buf(37) = x"89" and
                   s_cap_buf(38) = x"00" and s_cap_buf(39) = std_logic_vector(to_unsigned(8 + C_PAY_LEN, 8))
                report "FAIL [" & label_str & "]: UDP header port/length mismatch!" severity failure;

            -- 4) Framed Payload Byte 0 = 0xAA
            assert s_cap_buf(42) = x"AA"
                report "FAIL [" & label_str & "]: Payload Byte 0 != 0xAA!" severity failure;

            -- 5) Payload Bytes 1..2 = K (Little-Endian uint16)
            v_k_rx := to_integer(unsigned(std_logic_vector'(s_cap_buf(44) & s_cap_buf(43))));
            assert v_k_rx = C_K
                report "FAIL [" & label_str & "]: K mismatch! got=" & integer'image(v_k_rx)
                severity failure;

            -- 6) Sine Block: K x [0xCC, LSB, MSB] at offset 42 + 3 + 3*i
            for i in 0 to C_K - 1 loop
                v_off := 42 + 3 + 3 * i;
                assert s_cap_buf(v_off) = x"CC"
                    report "FAIL [" & label_str & "]: Missing 0xCC separator at sin index " & integer'image(i)
                    severity failure;
                v_sin_vec := s_cap_buf(v_off + 2) & s_cap_buf(v_off + 1); -- Little-Endian [LSB, MSB]
                v_sin_s16 := to_integer(signed(v_sin_vec));
                v_phase   := (start_phase + i * step_val) mod 65536;
                v_ref_sin := integer(round(32767.0 * sin(2.0 * MATH_PI * real(v_phase) / 65536.0)));
                assert abs(v_sin_s16 - v_ref_sin) <= 2
                    report "FAIL [" & label_str & "]: Sin[" & integer'image(i) & "] phase=" &
                           integer'image(v_phase) & " got=" & integer'image(v_sin_s16) &
                           " ref=" & integer'image(v_ref_sin)
                    severity failure;
            end loop;

            -- 7) MID_MARKER = 0xABCD Little-Endian (0xCD, 0xAB) at offset 42 + 3 + 3*K
            v_off := 42 + 3 + 3 * C_K;
            assert s_cap_buf(v_off) = x"CD" and s_cap_buf(v_off + 1) = x"AB"
                report "FAIL [" & label_str & "]: MID_MARKER != 0xCD 0xAB!" severity failure;

            -- 8) Cosine Block: K x [0xDD, LSB, MSB] at offset 42 + 5 + 3*K + 3*i
            for i in 0 to C_K - 1 loop
                v_off := 42 + 5 + 3 * C_K + 3 * i;
                assert s_cap_buf(v_off) = x"DD"
                    report "FAIL [" & label_str & "]: Missing 0xDD separator at cos index " & integer'image(i)
                    severity failure;
                v_cos_vec := s_cap_buf(v_off + 2) & s_cap_buf(v_off + 1); -- Little-Endian [LSB, MSB]
                v_cos_s16 := to_integer(signed(v_cos_vec));
                v_phase   := (start_phase + i * step_val) mod 65536;
                v_ref_cos := integer(round(32767.0 * cos(2.0 * MATH_PI * real(v_phase) / 65536.0)));
                assert abs(v_cos_s16 - v_ref_cos) <= 2
                    report "FAIL [" & label_str & "]: Cos[" & integer'image(i) & "] phase=" &
                           integer'image(v_phase) & " got=" & integer'image(v_cos_s16) &
                           " ref=" & integer'image(v_ref_cos)
                    severity failure;
            end loop;

            -- 9) END_MARKER = 0xCDEF Little-Endian (0xEF, 0xCD) at offset 42 + 5 + 6*K
            v_off := 42 + 5 + 6 * C_K;
            assert s_cap_buf(v_off) = x"EF" and s_cap_buf(v_off + 1) = x"CD"
                report "FAIL [" & label_str & "]: END_MARKER != 0xEF 0xCD!" severity failure;

            -- 10) Final Footer Byte = 0xBB at offset 42 + 7 + 6*K
            assert s_cap_buf(42 + 7 + 6 * C_K) = x"BB"
                report "FAIL [" & label_str & "]: Footer byte != 0xBB!" severity failure;
        end procedure verify_sincos_packet;

        variable v_bad_hdr   : t_byte_arr(0 to 4) := (x"55", x"AB", x"00", x"10", x"BB");
        variable v_bad_cmd   : t_byte_arr(0 to 4) := (x"AA", x"EE", x"00", x"10", x"BB");
        variable v_bad_ftr   : t_byte_arr(0 to 4) := (x"AA", x"AB", x"00", x"10", x"FF");
        variable v_short_pkt : t_byte_arr(0 to 3) := (x"AA", x"AB", x"00", x"10");
        variable v_long_pkt  : t_byte_arr(0 to 5) := (x"AA", x"AB", x"00", x"10", x"BB", x"00");
        variable v_cur_phase : integer := 0;

    begin
        s_tx_rst <= '1'; s_rx_rst <= '1';
        wait for 200 ns;
        s_tx_rst <= '0'; s_rx_rst <= '0';
        wait for 200 ns;

        ------------------------------------------------------------------------
        -- TEST 1: Idle Silence Before Any Command
        ------------------------------------------------------------------------
        report "=== TEST 1: Idle Silence Before Start ===" severity note;
        wait for 5 us;
        assert s_cap_done = '0' and s_app_run_en = '0'
            report "FAIL [TEST 1]: Unexpected packet transmitted before Start!" severity failure;
        report "PASS [TEST 1]: Silent while stopped." severity note;

        ------------------------------------------------------------------------
        -- TEST 2: Malformed / Wrong-Length Command Rejection
        ------------------------------------------------------------------------
        report "=== TEST 2: Malformed Command Rejection ===" severity note;
        send_udp_bytes(v_bad_hdr);   wait for 3 us;
        send_udp_bytes(v_bad_cmd);   wait for 3 us;
        send_udp_bytes(v_bad_ftr);   wait for 3 us;
        send_udp_bytes(v_short_pkt); wait for 3 us;
        send_udp_bytes(v_long_pkt);  wait for 3 us;
        assert s_cap_done = '0' and s_app_run_en = '0'
            report "FAIL [TEST 2]: Malformed command was erroneously accepted!" severity failure;
        report "PASS [TEST 2]: All 5 malformed command variants cleanly rejected!" severity note;

        ------------------------------------------------------------------------
        -- TEST 3: Start Command (+16384 = fs/4) -> Two Consecutive Packets
        ------------------------------------------------------------------------
        report "=== TEST 3: Start (+16384) & Phase Continuity Across 2 Packets ===" severity note;
        s_cap_clr <= '1'; wait for 30 ns; s_cap_clr <= '0'; wait for 30 ns;
        send_cmd(x"AB", 16384);

        -- Capture Packet #1 (phase starts at 0)
        wait until s_cap_done = '1' for 20 us;
        verify_sincos_packet(0, 16384, "TEST 3 PKT 1 (+16384)");
        report "PASS [TEST 3A]: Packet #1 exact framing + exact Q1.15 Sin/Cos (+16384)!" severity note;

        -- Clear capture and immediately catch Packet #2 (phase must continue at 10*16384 mod 65536 = 32768!)
        s_cap_clr <= '1'; wait for 16 ns; s_cap_clr <= '0';
        wait until s_cap_done = '1' for 20 us;
        v_cur_phase := (10 * 16384) mod 65536;
        verify_sincos_packet(v_cur_phase, 16384, "TEST 3 PKT 2 (+16384 continuous)");
        report "PASS [TEST 3B]: Packet #2 exact phase continuity & framing!" severity note;

        ------------------------------------------------------------------------
        -- TEST 4: Stop -> Start With Negative Frequency Step (-1234)
        ------------------------------------------------------------------------
        report "=== TEST 4: Negative Frequency Step (-1234) ===" severity note;
        send_cmd(x"CD", 0); -- Stop first so phase resets cleanly to 0 for exact check
        wait for 8 us;
        s_cap_clr <= '1'; wait for 30 ns; s_cap_clr <= '0'; wait for 30 ns;

        send_cmd(x"AB", -1234);
        wait until s_cap_done = '1' for 20 us;
        verify_sincos_packet(0, -1234, "TEST 4 PKT 1 (-1234)");

        s_cap_clr <= '1'; wait for 16 ns; s_cap_clr <= '0';
        wait until s_cap_done = '1' for 20 us;
        verify_sincos_packet((-10 * 1234) mod 65536, -1234, "TEST 4 PKT 2 (-1234 continuous)");
        report "PASS [TEST 4]: Negative frequency step (-1234) exact across 2 packets!" severity note;

        ------------------------------------------------------------------------
        -- TEST 5: Extreme Boundary Step (-32767)
        ------------------------------------------------------------------------
        report "=== TEST 5: Boundary Negative Step (-32767) ===" severity note;
        send_cmd(x"CD", 0);
        wait for 8 us;
        s_cap_clr <= '1'; wait for 30 ns; s_cap_clr <= '0'; wait for 30 ns;

        send_cmd(x"AB", -32767);
        wait until s_cap_done = '1' for 20 us;
        verify_sincos_packet(0, -32767, "TEST 5 (-32767)");
        report "PASS [TEST 5]: Extreme step (-32767) exact framing & Q1.15 values!" severity note;

        ------------------------------------------------------------------------
        -- TEST 6: Stop Command -> Clean Silence & Zero Underrun
        ------------------------------------------------------------------------
        report "=== TEST 6: Stop Command & Silence Verification ===" severity note;
        send_cmd(x"CD", 0);
        wait for 8 us; -- Allow any in-flight frame to finish cleanly
        s_cap_clr <= '1'; wait for 30 ns; s_cap_clr <= '0'; wait for 30 ns;
        wait for 12 us;
        assert s_cap_done = '0' and s_app_run_en = '0'
            report "FAIL [TEST 6]: FPGA kept transmitting after Stop command!" severity failure;
        report "PASS [TEST 6]: Streaming stopped cleanly!" severity note;

        ------------------------------------------------------------------------
        -- TEST 7: ARP Coexistence & Restart (+1000)
        ------------------------------------------------------------------------
        report "=== TEST 7: ARP Coexistence & Restart (+1000) ===" severity note;
        s_pc_sel_arp <= '1';
        for i in 0 to 41 loop
            s_pc_arp_v <= '1';
            s_pc_arp_d <= C_ARP_REQ(i);
            if i = 41 then s_pc_arp_l <= '1'; else s_pc_arp_l <= '0'; end if;
            loop
                wait until rising_edge(s_rx_clk);
                exit when s_pc_mac_in_r = '1';
            end loop;
        end loop;
        s_pc_arp_v <= '0'; s_pc_arp_l <= '0';

        wait until s_cap_done = '1' for 20 us;
        assert s_cap_done = '1' and s_cap_tuser = '0' and s_cap_cnt = 60 and
               s_cap_buf(12) = x"08" and s_cap_buf(13) = x"06" and s_cap_buf(21) = x"02"
            report "FAIL [TEST 7A]: ARP Reply failed!" severity failure;

        s_cap_clr <= '1'; wait for 30 ns; s_cap_clr <= '0'; wait for 30 ns;
        send_cmd(x"AB", 1000);
        wait until s_cap_done = '1' for 20 us;
        verify_sincos_packet(0, 1000, "TEST 7B RESTART (+1000)");
        report "PASS [TEST 7]: ARP Reply & clean phase-zero Restart (+1000) OK!" severity note;

        ------------------------------------------------------------------------
        -- TEST 8: 100 Mbps Backpressure Stress Test (tready active 1-in-10 clks)
        ------------------------------------------------------------------------
        report "=== TEST 8: 100 Mbps Backpressure (tready 1-in-10 cycles) ===" severity note;
        send_cmd(x"CD", 0);
        wait for 8 us;
        s_slow_mode <= '1';
        s_cap_clr <= '1'; wait for 30 ns; s_cap_clr <= '0'; wait for 30 ns;

        send_cmd(x"AB", 2500);
        wait until s_cap_done = '1' for 100 us;
        verify_sincos_packet(0, 2500, "TEST 8 BACKPRESSURE (+2500)");
        s_slow_mode <= '0';
        report "PASS [TEST 8]: 100 Mbps backpressure streaming exact & zero underrun!" severity note;

        assert s_underrun_lat = '0'
            report "FAIL: TX MAC Underrun occurred during simulation!" severity failure;

        report "=================================================================" severity note;
        report "ALL 8 END-TO-END SIN/COS UDP PROTOCOL & WAVEFORM TESTS PASSED!" severity note;
        report "=================================================================" severity note;

        s_sim_done <= '1';
        wait;
    end process p_stim;

end architecture sim;
