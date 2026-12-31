--------------------------------------------------------------------------------
-- Module Name : udp_sincos_tx_engine
-- Description : Generates phase-continuous Q1.15 Sine & Cosine sample blocks via
--               dds_sincos_q15 and streams exact Little-Endian framed UDP
--               payloads (length = 8 + 6*K bytes) with ZERO bubbles to
--               rtl8211f_udp_core's s_udp_tx_* interface.
--
--               Framed UDP Payload Structure (Little-Endian):
--                 Byte 0                 : 0xAA (Start Header)
--                 Bytes 1..2             : K (uint16 LE: [K_LSB, K_MSB])
--                 Bytes 3 .. 3+3K-1      : K x [0xCC, sin_LSB, sin_MSB]
--                 Bytes 3+3K .. 4+3K     : MID_MARKER (default 0xCD, 0xAB = 0xABCD LE)
--                 Bytes 5+3K .. 5+6K-1   : K x [0xDD, cos_LSB, cos_MSB]
--                 Bytes 5+6K .. 6+6K     : END_MARKER (default 0xEF, 0xCD = 0xCDEF LE)
--                 Byte 7+6K              : 0xBB (End Footer, tlast = '1')
--
--               Xilinx UG949/UG901 compliant:
--                 - Clock-only sensitivity list, Active-High synchronous reset
--                 - ZERO variables, ZERO custom functions, ZERO booleans
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity udp_sincos_tx_engine is
    generic (
        -- Samples per UDP packet K (1..244 -> payload = 8 + 6*K <= 1472 bytes MTU)
        G_SAMPLES_PER_PKT : integer range 1 to 244   := 100;

        -- Packet transmission period in i_clk cycles (e.g., 2_500_000 @ 125 MHz = 50 pkt/s)
        G_PKT_PERIOD_CLKS : positive                 := 2_500_000;

        -- Configurable 2-byte Mid/End Markers (Default: 0xABCD LE & 0xCDEF LE)
        G_MID_MARKER_B0   : integer range 0 to 255   := 16#CD#;
        G_MID_MARKER_B1   : integer range 0 to 255   := 16#AB#;
        G_END_MARKER_B0   : integer range 0 to 255   := 16#EF#;
        G_END_MARKER_B1   : integer range 0 to 255   := 16#CD#;

        -- UDP Port Routing (0 = reply to sender's UDP src port; 1 = fixed G_FIXED_DST_PORT)
        G_UDP_SRC_PORT    : integer range 1 to 65535 := 5000;
        G_USE_FIXED_PORT  : integer range 0 to 1     := 0;
        G_FIXED_DST_PORT  : integer range 1 to 65535 := 5001
    );
    port (
        i_clk           : in  std_logic;
        i_rst           : in  std_logic; -- Active-High synchronous reset

        -- Control Inputs (from udp_cmd_parser)
        i_run_en        : in  std_logic;
        i_freq_step     : in  signed(15 downto 0);
        i_dst_mac       : in  std_logic_vector(47 downto 0);
        i_dst_ip        : in  std_logic_vector(31 downto 0);
        i_dst_port      : in  std_logic_vector(15 downto 0);
        i_dst_valid     : in  std_logic;

        -- UDP TX Metadata & AXI4-Stream Master Interface (to rtl8211f_udp_core)
        o_tx_dst_mac    : out std_logic_vector(47 downto 0);
        o_tx_dst_ip     : out std_logic_vector(31 downto 0);
        o_tx_src_port   : out std_logic_vector(15 downto 0);
        o_tx_dst_port   : out std_logic_vector(15 downto 0);
        o_tx_pay_len    : out std_logic_vector(15 downto 0);
        m_udp_tx_tdata  : out std_logic_vector(7 downto 0);
        m_udp_tx_tvalid : out std_logic;
        m_udp_tx_tlast  : out std_logic;
        m_udp_tx_tready : in  std_logic;
        i_udp_tx_done   : in  std_logic
    );
end entity udp_sincos_tx_engine;

architecture rtl of udp_sincos_tx_engine is

    constant C_K_U16       : unsigned(15 downto 0)        := to_unsigned(G_SAMPLES_PER_PKT, 16);
    constant C_K_LSB       : std_logic_vector(7 downto 0) := std_logic_vector(C_K_U16(7 downto 0));
    constant C_K_MSB       : std_logic_vector(7 downto 0) := std_logic_vector(C_K_U16(15 downto 8));
    constant C_K_LAST_U8   : unsigned(7 downto 0)         := to_unsigned(G_SAMPLES_PER_PKT - 1, 8);
    constant C_K_U9        : unsigned(8 downto 0)         := to_unsigned(G_SAMPLES_PER_PKT, 9);
    constant C_K_LAST_U9   : unsigned(8 downto 0)         := to_unsigned(G_SAMPLES_PER_PKT - 1, 9);

    constant C_PAYLOAD_LEN : std_logic_vector(15 downto 0) :=
        std_logic_vector(to_unsigned(8 + (6 * G_SAMPLES_PER_PKT), 16));

    constant C_MID_B0      : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_MID_MARKER_B0, 8));
    constant C_MID_B1      : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_MID_MARKER_B1, 8));
    constant C_END_B0      : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_END_MARKER_B0, 8));
    constant C_END_B1      : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(G_END_MARKER_B1, 8));

    constant C_SRC_PORT    : std_logic_vector(15 downto 0) := std_logic_vector(to_unsigned(G_UDP_SRC_PORT, 16));
    constant C_FIXED_PORT  : std_logic_vector(15 downto 0) := std_logic_vector(to_unsigned(G_FIXED_DST_PORT, 16));
    constant C_PERIOD_LOAD : unsigned(31 downto 0)         := to_unsigned(G_PKT_PERIOD_CLKS - 1, 32);

    -- Sample Block Buffers (256 x 16-bit each; supports K up to 244)
    type t_sample_ram is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_sin_mem : t_sample_ram := (others => (others => '0'));
    signal r_cos_mem : t_sample_ram := (others => (others => '0'));

    -- FSM States
    type t_state is (
        ST_IDLE,
        ST_GEN,
        ST_PREFETCH,
        ST_TX_HDR_0,
        ST_TX_HDR_1,
        ST_TX_HDR_2,
        ST_TX_SIN_SEP,
        ST_TX_SIN_LSB,
        ST_TX_SIN_MSB,
        ST_TX_MID_0,
        ST_TX_MID_1,
        ST_TX_COS_SEP,
        ST_TX_COS_LSB,
        ST_TX_COS_MSB,
        ST_TX_END_0,
        ST_TX_END_1,
        ST_TX_FOOTER,
        ST_WAIT_DONE
    );

    signal r_state        : t_state := ST_IDLE;

    -- DDS interface & phase accumulator
    signal r_phase_acc    : unsigned(15 downto 0) := (others => '0');
    signal r_cur_step     : signed(15 downto 0)   := (others => '0');
    signal r_dds_in_valid : std_logic := '0';
    signal r_dds_in_phase : unsigned(15 downto 0) := (others => '0');
    signal s_dds_out_v    : std_logic;
    signal s_dds_out_sin  : signed(15 downto 0);
    signal s_dds_out_cos  : signed(15 downto 0);

    -- Generation & Pacing Counters
    signal r_interval_cnt : unsigned(31 downto 0) := (others => '0');
    signal r_gen_in_cnt   : unsigned(8 downto 0)  := (others => '0');
    signal r_gen_out_cnt  : unsigned(8 downto 0)  := (others => '0');

    -- Synchronous Buffer Read Port
    signal r_rd_idx       : unsigned(7 downto 0) := (others => '0');
    signal r_sample_idx   : unsigned(7 downto 0) := (others => '0');
    signal r_sin_rd_q     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_cos_rd_q     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_msb_hold     : std_logic_vector(7 downto 0)  := (others => '0');

    -- Latched TX Packet Destination
    signal r_tx_dst_mac   : std_logic_vector(47 downto 0) := (others => '0');
    signal r_tx_dst_ip    : std_logic_vector(31 downto 0) := (others => '0');
    signal r_tx_dst_port  : std_logic_vector(15 downto 0) := (others => '0');

    -- Registered AXI4-Stream Master Outputs
    signal r_tx_tdata     : std_logic_vector(7 downto 0) := (others => '0');
    signal r_tx_tvalid    : std_logic := '0';
    signal r_tx_tlast     : std_logic := '0';

begin

    -- High-Accuracy Q1.15 Sin/Cos DDS Instance
    u_dds : entity work.dds_sincos_q15
        port map (
            i_clk   => i_clk,
            i_rst   => i_rst,
            i_valid => r_dds_in_valid,
            i_phase => r_dds_in_phase,
            o_valid => s_dds_out_v,
            o_sin   => s_dds_out_sin,
            o_cos   => s_dds_out_cos
        );

    -- Dedicated synchronous write port for sample buffers (no reset -> clean RAM inference)
    p_ram_wr : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if (r_state = ST_GEN) and (s_dds_out_v = '1') then
                r_sin_mem(to_integer(r_gen_out_cnt(7 downto 0))) <= std_logic_vector(s_dds_out_sin);
                r_cos_mem(to_integer(r_gen_out_cnt(7 downto 0))) <= std_logic_vector(s_dds_out_cos);
            end if;
        end if;
    end process p_ram_wr;

    -- Dedicated synchronous read port for sample buffers (1-cycle latency, pre-fetched)
    p_ram_rd : process(i_clk)
    begin
        if rising_edge(i_clk) then
            r_sin_rd_q <= r_sin_mem(to_integer(r_rd_idx));
            r_cos_rd_q <= r_cos_mem(to_integer(r_rd_idx));
        end if;
    end process p_ram_rd;

    -- Main DDS Packet Generation & Zero-Bubble Framed TX FSM
    p_tx_fsm : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_state        <= ST_IDLE;
                r_phase_acc    <= (others => '0');
                r_cur_step     <= (others => '0');
                r_dds_in_valid <= '0';
                r_dds_in_phase <= (others => '0');
                r_interval_cnt <= (others => '0');
                r_gen_in_cnt   <= (others => '0');
                r_gen_out_cnt  <= (others => '0');
                r_rd_idx       <= (others => '0');
                r_sample_idx   <= (others => '0');
                r_msb_hold     <= (others => '0');
                r_tx_dst_mac   <= (others => '0');
                r_tx_dst_ip    <= (others => '0');
                r_tx_dst_port  <= (others => '0');
                r_tx_tdata     <= (others => '0');
                r_tx_tvalid    <= '0';
                r_tx_tlast     <= '0';
            else
                -- Default DDS input strobe
                r_dds_in_valid <= '0';

                -- Free-running interval countdown (keeps steady packet cadence)
                if r_interval_cnt > to_unsigned(0, 32) then
                    r_interval_cnt <= r_interval_cnt - 1;
                end if;

                case r_state is

                    when ST_IDLE =>
                        r_tx_tvalid <= '0';
                        r_tx_tlast  <= '0';

                        if (i_run_en = '0') or (i_dst_valid = '0') then
                            -- Stopped: reset phase & timer so next Start begins cleanly at 0 deg immediately
                            r_phase_acc    <= (others => '0');
                            r_interval_cnt <= (others => '0');
                        elsif r_interval_cnt = to_unsigned(0, 32) then
                            -- Trigger next K-sample packet!
                            r_cur_step     <= i_freq_step;
                            r_tx_dst_mac   <= i_dst_mac;
                            r_tx_dst_ip    <= i_dst_ip;
                            if G_USE_FIXED_PORT = 1 then
                                r_tx_dst_port <= C_FIXED_PORT;
                            else
                                r_tx_dst_port <= i_dst_port;
                            end if;
                            r_interval_cnt <= C_PERIOD_LOAD;
                            r_gen_in_cnt   <= (others => '0');
                            r_gen_out_cnt  <= (others => '0');
                            r_state        <= ST_GEN;
                        end if;

                    when ST_GEN =>
                        -- Feed K consecutive phases into pipelined DDS
                        if r_gen_in_cnt < C_K_U9 then
                            r_dds_in_valid <= '1';
                            r_dds_in_phase <= r_phase_acc;
                            r_phase_acc    <= r_phase_acc + unsigned(r_cur_step);
                            r_gen_in_cnt   <= r_gen_in_cnt + 1;
                        end if;

                        -- Track K completed (Sin, Cos) writes into buffers
                        if s_dds_out_v = '1' then
                            if r_gen_out_cnt = C_K_LAST_U9 then
                                r_rd_idx <= (others => '0');
                                r_state  <= ST_PREFETCH;
                            else
                                r_gen_out_cnt <= r_gen_out_cnt + 1;
                            end if;
                        end if;

                    when ST_PREFETCH =>
                        -- p_ram_rd captures sin[0] on this clock; assert Byte 0 (0xAA)
                        r_tx_tdata  <= x"AA";
                        r_tx_tvalid <= '1';
                        r_tx_tlast  <= '0';
                        r_state     <= ST_TX_HDR_0;

                    when ST_TX_HDR_0 =>
                        -- Byte 0 = 0xAA accepted -> load Byte 1 = K_LSB
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= C_K_LSB;
                            r_state    <= ST_TX_HDR_1;
                        end if;

                    when ST_TX_HDR_1 =>
                        -- Byte 1 = K_LSB accepted -> load Byte 2 = K_MSB
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= C_K_MSB;
                            r_state    <= ST_TX_HDR_2;
                        end if;

                    when ST_TX_HDR_2 =>
                        -- Byte 2 = K_MSB accepted -> start Sine block (0xCC)
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata   <= x"CC";
                            r_sample_idx <= (others => '0');
                            r_state      <= ST_TX_SIN_SEP;
                        end if;

                    when ST_TX_SIN_SEP =>
                        -- 0xCC accepted -> load sin[i] LSB, hold sin[i] MSB, prefetch sin[i+1]
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= r_sin_rd_q(7 downto 0);
                            r_msb_hold <= r_sin_rd_q(15 downto 8);
                            r_rd_idx   <= r_sample_idx + 1;
                            r_state    <= ST_TX_SIN_LSB;
                        end if;

                    when ST_TX_SIN_LSB =>
                        -- sin[i] LSB accepted -> load sin[i] MSB
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= r_msb_hold;
                            r_state    <= ST_TX_SIN_MSB;
                        end if;

                    when ST_TX_SIN_MSB =>
                        -- sin[i] MSB accepted -> next Sine sample OR MID_MARKER (0xCD, 0xAB)
                        if m_udp_tx_tready = '1' then
                            if r_sample_idx = C_K_LAST_U8 then
                                r_tx_tdata <= C_MID_B0;
                                r_rd_idx   <= (others => '0'); -- Prefetch cos[0] during MID_0
                                r_state    <= ST_TX_MID_0;
                            else
                                r_sample_idx <= r_sample_idx + 1;
                                r_tx_tdata   <= x"CC";
                                r_state      <= ST_TX_SIN_SEP;
                            end if;
                        end if;

                    when ST_TX_MID_0 =>
                        -- MID_MARKER byte 0 (0xCD) accepted -> load byte 1 (0xAB)
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= C_MID_B1;
                            r_state    <= ST_TX_MID_1;
                        end if;

                    when ST_TX_MID_1 =>
                        -- MID_MARKER byte 1 (0xAB) accepted -> start Cosine block (0xDD)
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata   <= x"DD";
                            r_sample_idx <= (others => '0');
                            r_state      <= ST_TX_COS_SEP;
                        end if;

                    when ST_TX_COS_SEP =>
                        -- 0xDD accepted -> load cos[i] LSB, hold cos[i] MSB, prefetch cos[i+1]
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= r_cos_rd_q(7 downto 0);
                            r_msb_hold <= r_cos_rd_q(15 downto 8);
                            r_rd_idx   <= r_sample_idx + 1;
                            r_state    <= ST_TX_COS_LSB;
                        end if;

                    when ST_TX_COS_LSB =>
                        -- cos[i] LSB accepted -> load cos[i] MSB
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= r_msb_hold;
                            r_state    <= ST_TX_COS_MSB;
                        end if;

                    when ST_TX_COS_MSB =>
                        -- cos[i] MSB accepted -> next Cosine sample OR END_MARKER (0xEF, 0xCD)
                        if m_udp_tx_tready = '1' then
                            if r_sample_idx = C_K_LAST_U8 then
                                r_tx_tdata <= C_END_B0;
                                r_state    <= ST_TX_END_0;
                            else
                                r_sample_idx <= r_sample_idx + 1;
                                r_tx_tdata   <= x"DD";
                                r_state      <= ST_TX_COS_SEP;
                            end if;
                        end if;

                    when ST_TX_END_0 =>
                        -- END_MARKER byte 0 (0xEF) accepted -> load byte 1 (0xCD)
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= C_END_B1;
                            r_state    <= ST_TX_END_1;
                        end if;

                    when ST_TX_END_1 =>
                        -- END_MARKER byte 1 (0xCD) accepted -> load Footer 0xBB with tlast='1'
                        if m_udp_tx_tready = '1' then
                            r_tx_tdata <= x"BB";
                            r_tx_tlast <= '1';
                            r_state    <= ST_TX_FOOTER;
                        end if;

                    when ST_TX_FOOTER =>
                        -- Final byte 0xBB accepted -> wait for eth_udp_tx completion pulse
                        if m_udp_tx_tready = '1' then
                            r_tx_tvalid <= '0';
                            r_tx_tlast  <= '0';
                            r_state     <= ST_WAIT_DONE;
                        end if;

                    when ST_WAIT_DONE =>
                        if i_udp_tx_done = '1' then
                            r_state <= ST_IDLE;
                        end if;

                end case;
            end if;
        end if;
    end process p_tx_fsm;

    o_tx_dst_mac    <= r_tx_dst_mac;
    o_tx_dst_ip     <= r_tx_dst_ip;
    o_tx_src_port   <= C_SRC_PORT;
    o_tx_dst_port   <= r_tx_dst_port;
    o_tx_pay_len    <= C_PAYLOAD_LEN;
    m_udp_tx_tdata  <= r_tx_tdata;
    m_udp_tx_tvalid <= r_tx_tvalid;
    m_udp_tx_tlast  <= r_tx_tlast;

end architecture rtl;
