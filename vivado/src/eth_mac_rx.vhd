--------------------------------------------------------------------------------
-- Module Name : eth_mac_rx
-- Description : IEEE 802.3 Ethernet RX MAC with standard 8-bit AXI4-Stream
--               master interface (Xilinx TEMAC PG051 tuser convention).
--               Works transparently at 1000M / 100M / 10M using Block 3's
--               uniform byte interface (i_rx_dv, i_rx_en, i_rx_er, i_rx_data).
--
--               Features:
--                 - Synchronizes on Preamble (0x55) -> SFD (0xD5)
--                 - 5-byte shift pipeline cleanly strips the 4-byte FCS
--                 - Verifies IEEE 802.3 CRC-32 magic residue (0xDEBB20E3)
--                 - Checks PHY RX_ER, min wire length (64B), and max frame length
--                 - Asserts m_axis_tlast on the EXACT last payload byte with:
--                     m_axis_tuser = '0' -> GOOD frame
--                     m_axis_tuser = '1' -> BAD frame (CRC / RX_ER / length error)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity eth_mac_rx is
    generic (
        G_MIN_PAYLOAD_BYTES : positive := 60;   -- Min payload+header bytes (60 -> 64-byte wire min with FCS)
        G_MAX_FRAME_BYTES   : positive := 1522  -- Max total wire bytes including 4-byte FCS (1518 + 4B VLAN)
    );
    port (
        i_rx_clk      : in  std_logic;                    -- BUFG-buffered RX clock from Block 3
        i_rx_rst      : in  std_logic;                    -- Active-High synchronous reset

        -- Upstream Block 3 (rgmii_rx) Byte Interface
        i_rx_dv       : in  std_logic;
        i_rx_en       : in  std_logic;
        i_rx_er       : in  std_logic;
        i_rx_data     : in  std_logic_vector(7 downto 0);

        -- AXI4-Stream Master Interface (clean Ethernet frame: DestMAC .. Payload, FCS stripped!)
        m_axis_tdata  : out std_logic_vector(7 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tlast  : out std_logic;
        m_axis_tuser  : out std_logic;                    -- Valid on tlast='1': '0'=GOOD, '1'=BAD frame

        -- Diagnostic Status Pulses (in i_rx_clk domain)
        o_rx_pkt_good : out std_logic;                    -- 1-cycle pulse on valid CRC & length frame
        o_rx_pkt_bad  : out std_logic                     -- 1-cycle pulse on CRC / RX_ER / length error
    );
end entity eth_mac_rx;

architecture rtl of eth_mac_rx is

    constant C_MIN_WIRE_BYTES : positive := G_MIN_PAYLOAD_BYTES + 4;
    constant C_LEN_LIMIT_MAX  : positive := G_MAX_FRAME_BYTES + 1;
    constant C_LEN_WIDTH      : positive := integer(ceil(log2(real(C_LEN_LIMIT_MAX + 1))));

    constant C_MIN_WIRE_U     : unsigned(C_LEN_WIDTH - 1 downto 0) := to_unsigned(C_MIN_WIRE_BYTES, C_LEN_WIDTH);
    constant C_MAX_WIRE_U     : unsigned(C_LEN_WIDTH - 1 downto 0) := to_unsigned(G_MAX_FRAME_BYTES, C_LEN_WIDTH);
    constant C_LEN_SAT_U      : unsigned(C_LEN_WIDTH - 1 downto 0) := to_unsigned(C_LEN_LIMIT_MAX, C_LEN_WIDTH);

    type t_state is (ST_WAIT_SFD, ST_RX_FRAME);

    signal r_state       : t_state := ST_WAIT_SFD;
    signal r_seen_55     : std_logic := '0';

    -- 5-byte shift pipeline: strips 4-byte FCS and aligns tlast + tuser on exact last payload byte
    signal r_pipe_0      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pipe_1      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pipe_2      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pipe_3      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pipe_4      : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pipe_cnt    : unsigned(2 downto 0) := (others => '0'); -- Counts 0..5

    signal r_frame_len   : unsigned(C_LEN_WIDTH - 1 downto 0) := (others => '0');
    signal r_frame_err   : std_logic := '0';

    -- Registered AXI4-Stream & diagnostic outputs
    signal r_tdata       : std_logic_vector(7 downto 0) := (others => '0');
    signal r_tvalid      : std_logic := '0';
    signal r_tlast       : std_logic := '0';
    signal r_tuser       : std_logic := '0';
    signal r_pkt_good    : std_logic := '0';
    signal r_pkt_bad     : std_logic := '0';

    -- CRC-32 engine signals
    signal s_crc_init    : std_logic;
    signal s_crc_en      : std_logic;
    signal s_crc_ok      : std_logic;

begin

    -- Keep CRC initialized to 0xFFFFFFFF until SFD is detected; feed all frame + FCS bytes
    s_crc_init <= '1' when r_state = ST_WAIT_SFD else '0';
    s_crc_en   <= '1' when (r_state = ST_RX_FRAME) and (i_rx_dv = '1') and (i_rx_en = '1') else '0';

    u_rx_crc32 : entity work.eth_crc32
        port map (
            i_clk    => i_rx_clk,
            i_rst    => i_rx_rst,
            i_init   => s_crc_init,
            i_en     => s_crc_en,
            i_data   => i_rx_data,
            o_crc    => open,
            o_crc_ok => s_crc_ok
        );

    -- RX MAC FSM (clock-only sensitivity, Active-High synchronous reset)
    p_rx_fsm : process(i_rx_clk)
        variable v_bad_frame : std_logic;
    begin
        if rising_edge(i_rx_clk) then
            if i_rx_rst = '1' then
                r_state     <= ST_WAIT_SFD;
                r_seen_55   <= '0';
                r_pipe_0    <= (others => '0');
                r_pipe_1    <= (others => '0');
                r_pipe_2    <= (others => '0');
                r_pipe_3    <= (others => '0');
                r_pipe_4    <= (others => '0');
                r_pipe_cnt  <= (others => '0');
                r_frame_len <= (others => '0');
                r_frame_err <= '0';
                r_tdata     <= (others => '0');
                r_tvalid    <= '0';
                r_tlast     <= '0';
                r_tuser     <= '0';
                r_pkt_good  <= '0';
                r_pkt_bad   <= '0';
            else
                -- Default single-cycle strobes
                r_tvalid   <= '0';
                r_tlast    <= '0';
                r_tuser    <= '0';
                r_pkt_good <= '0';
                r_pkt_bad  <= '0';

                case r_state is

                    when ST_WAIT_SFD =>
                        r_pipe_cnt  <= (others => '0');
                        r_frame_len <= (others => '0');
                        r_frame_err <= '0';

                        if i_rx_dv = '0' then
                            r_seen_55 <= '0';
                        elsif i_rx_en = '1' then
                            if i_rx_er = '1' then
                                r_seen_55 <= '0';
                            elsif (r_seen_55 = '1') and (i_rx_data = x"D5") then
                                -- Valid Ethernet SFD detected! Begin capturing frame bytes
                                r_seen_55 <= '0';
                                r_state   <= ST_RX_FRAME;
                            elsif i_rx_data = x"55" then
                                r_seen_55 <= '1';
                            else
                                r_seen_55 <= '0';
                            end if;
                        end if;

                    when ST_RX_FRAME =>
                        if i_rx_dv = '1' then
                            if i_rx_en = '1' then
                                if i_rx_er = '1' then
                                    r_frame_err <= '1';
                                end if;

                                -- Count total wire bytes after SFD (saturate above max length)
                                if r_frame_len < C_LEN_SAT_U then
                                    r_frame_len <= r_frame_len + 1;
                                end if;

                                -- Advance 5-byte shift pipeline
                                r_pipe_0 <= i_rx_data;
                                r_pipe_1 <= r_pipe_0;
                                r_pipe_2 <= r_pipe_1;
                                r_pipe_3 <= r_pipe_2;
                                r_pipe_4 <= r_pipe_3;

                                if r_pipe_cnt < to_unsigned(5, 3) then
                                    r_pipe_cnt <= r_pipe_cnt + 1;
                                else
                                    -- Pipeline full: emit oldest byte (guaranteed NOT part of 4-byte FCS)
                                    r_tdata  <= r_pipe_4;
                                    r_tvalid <= '1';
                                    r_tlast  <= '0';
                                    r_tuser  <= '0';
                                end if;
                            end if;

                        else
                            -- End of frame (i_rx_dv = '0'):
                            -- CRC engine already processed FCS3 on previous cycle -> s_crc_ok is valid NOW!
                            if (s_crc_ok = '1') and (r_frame_err = '0') and
                               (r_frame_len >= C_MIN_WIRE_U) and (r_frame_len <= C_MAX_WIRE_U) then
                                v_bad_frame := '0';
                            else
                                v_bad_frame := '1';
                            end if;

                            if r_pipe_cnt = to_unsigned(5, 3) then
                                -- Emit final payload byte (r_pipe_4) with tlast='1' and CRC/error verdict on tuser
                                -- (r_pipe_3..0 hold the 4 FCS bytes and are discarded!)
                                r_tdata  <= r_pipe_4;
                                r_tvalid <= '1';
                                r_tlast  <= '1';
                                r_tuser  <= v_bad_frame;

                                if v_bad_frame = '0' then
                                    r_pkt_good <= '1';
                                else
                                    r_pkt_bad <= '1';
                                end if;
                            elsif r_pipe_cnt > to_unsigned(0, 3) then
                                -- Ultra-short runt (< 5 wire bytes): no AXI-Stream started, just flag bad packet
                                r_pkt_bad <= '1';
                            end if;

                            r_seen_55 <= '0';
                            r_state   <= ST_WAIT_SFD;
                        end if;

                end case;
            end if;
        end if;
    end process p_rx_fsm;

    m_axis_tdata  <= r_tdata;
    m_axis_tvalid <= r_tvalid;
    m_axis_tlast  <= r_tlast;
    m_axis_tuser  <= r_tuser;
    o_rx_pkt_good <= r_pkt_good;
    o_rx_pkt_bad  <= r_pkt_bad;

end architecture rtl;