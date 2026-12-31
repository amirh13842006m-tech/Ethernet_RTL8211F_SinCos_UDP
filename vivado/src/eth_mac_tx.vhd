--------------------------------------------------------------------------------
-- Module Name : eth_mac_tx
-- Description : IEEE 802.3 Ethernet TX MAC with standard 8-bit AXI4-Stream
--               slave interface. Works transparently at 1000M / 100M / 10M
--               using Block 3's byte-rate strobe i_mac_tx_en.
--
--               Features:
--                 - Generates 7-byte Preamble (0x55) + 1-byte SFD (0xD5)
--                 - Automatic zero-padding to G_MIN_PAYLOAD_BYTES (default 60)
--                 - Zero-bubble 4-byte IEEE 802.3 CRC-32 (FCS) insertion
--                 - Enforces exact G_IFG_BYTES (default 12) Inter-Frame Gap
--                 - Underrun protection (asserts o_tx_er if tvalid drops mid-frame)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity eth_mac_tx is
    generic (
        G_MIN_PAYLOAD_BYTES : positive := 60; -- Min bytes before FCS (60 -> 64-byte IEEE min frame)
        G_IFG_BYTES         : positive := 12  -- Inter-Frame Gap in byte-times (IEEE min = 12 = 96 bit-times)
    );
    port (
        i_tx_clk       : in  std_logic;                    -- 125 MHz TX clock
        i_tx_rst       : in  std_logic;                    -- Active-High synchronous reset

        -- AXI4-Stream Slave Interface (input Ethernet frame: DestMAC .. Payload, NO Preamble/FCS)
        s_axis_tdata   : in  std_logic_vector(7 downto 0);
        s_axis_tvalid  : in  std_logic;
        s_axis_tlast   : in  std_logic;
        s_axis_tready  : out std_logic;

        -- Downstream Block 3 (rgmii_tx) Byte Interface
        i_mac_tx_en    : in  std_logic;                    -- Byte-rate accept strobe from rgmii_tx
        o_tx_en        : out std_logic;                    -- Connect to rgmii_tx i_tx_en
        o_tx_er        : out std_logic;                    -- Connect to rgmii_tx i_tx_er
        o_tx_data      : out std_logic_vector(7 downto 0); -- Connect to rgmii_tx i_tx_data

        -- Diagnostic Status Pulses
        o_tx_pkt_done  : out std_logic;                    -- 1-cycle pulse when a frame finishes cleanly
        o_tx_underrun  : out std_logic                     -- 1-cycle pulse if s_axis_tvalid dropped mid-frame
    );
end entity eth_mac_tx;

architecture rtl of eth_mac_tx is

    -- Compute counter width cleanly using ieee.math_real (handles preamble 8, IFG, and min payload)
    constant C_MAX_1       : positive := integer(
        0.5 * (real(G_MIN_PAYLOAD_BYTES) + real(G_IFG_BYTES) +
               abs(real(G_MIN_PAYLOAD_BYTES) - real(G_IFG_BYTES)))
    );
    constant C_MAX_CNT     : positive := integer(
        0.5 * (real(C_MAX_1) + 12.0 + abs(real(C_MAX_1) - 12.0))
    );
    constant C_CNT_WIDTH   : positive := integer(ceil(log2(real(C_MAX_CNT + 2))));

    constant C_PRE_LAST    : unsigned(C_CNT_WIDTH - 1 downto 0) := to_unsigned(7, C_CNT_WIDTH);
    constant C_PAD_LAST    : unsigned(C_CNT_WIDTH - 1 downto 0) := to_unsigned(G_MIN_PAYLOAD_BYTES - 1, C_CNT_WIDTH);
    constant C_FCS_LAST    : unsigned(C_CNT_WIDTH - 1 downto 0) := to_unsigned(3, C_CNT_WIDTH);
    constant C_IFG_LAST    : unsigned(C_CNT_WIDTH - 1 downto 0) := to_unsigned(G_IFG_BYTES - 1, C_CNT_WIDTH);

    constant Byte_PRE    : STD_LOGIC_VECTOR(7 downto 0)         := x"55";
    constant Byte_SFD    : STD_LOGIC_VECTOR(7 downto 0)         := x"D5";

    type t_state is (ST_IDLE, ST_PREAMBLE, ST_PAYLOAD, ST_PAD, ST_FCS, ST_IFG);

    signal r_state         : t_state := ST_IDLE;
    signal r_byte_cnt      : unsigned(C_CNT_WIDTH - 1 downto 0) := (others => '0');
    signal r_fcs_buf       : std_logic_vector(23 downto 0) := (others => '0');

    signal r_tx_en         : std_logic := '0';
    signal r_tx_er         : std_logic := '0';
    signal r_tx_data       : std_logic_vector(7 downto 0) := (others => '0');
    signal r_tx_pkt_done   : std_logic := '0';
    signal r_tx_underrun   : std_logic := '0';

    -- CRC-32 engine signals
    signal s_crc_init      : std_logic;
    signal s_crc_en        : std_logic;
    signal s_crc_data      : std_logic_vector(7 downto 0);
    signal s_crc_val       : std_logic_vector(31 downto 0);
    signal s_tready        : std_logic;

begin

    -- AXI4-Stream tready: accept payload bytes only in ST_PAYLOAD on rgmii_tx byte-rate ticks
    s_tready      <= '1' when (r_state = ST_PAYLOAD) and (i_mac_tx_en = '1') else '0';
    s_axis_tready <= s_tready;

    -- Drive CRC-32 engine directly on payload & pad bytes
    s_crc_init <= '1' when (r_state = ST_IDLE) or (r_state = ST_PREAMBLE) else '0';
    s_crc_en   <= '1' when (i_mac_tx_en = '1') and
                           (((r_state = ST_PAYLOAD) and (s_axis_tvalid = '1')) or
                            (r_state = ST_PAD)) else '0';
    s_crc_data <= s_axis_tdata when r_state = ST_PAYLOAD else x"00";

    u_tx_crc32 : entity work.eth_crc32
        port map (
            i_clk    => i_tx_clk,
            i_rst    => i_tx_rst,
            i_init   => s_crc_init,
            i_en     => s_crc_en,
            i_data   => s_crc_data,
            o_crc    => s_crc_val,
            o_crc_ok => open
        );

    -- TX MAC FSM (clock-only sensitivity, Active-High synchronous reset)
    p_tx_fsm : process(i_tx_clk)
    begin
        if rising_edge(i_tx_clk) then
            if i_tx_rst = '1' then
                r_state       <= ST_IDLE;
                r_byte_cnt    <= (others => '0');
                r_fcs_buf     <= (others => '0');
                r_tx_en       <= '0';
                r_tx_er       <= '0';
                r_tx_data     <= (others => '0');
                r_tx_pkt_done <= '0';
                r_tx_underrun <= '0';
            else
                -- Default 1-cycle status pulses
                r_tx_pkt_done <= '0';
                r_tx_underrun <= '0';

                if i_mac_tx_en = '1' then
                    case r_state is

                        when ST_IDLE =>
                            r_tx_er <= '0';
                            if s_axis_tvalid = '1' then
                                -- Load Preamble Byte 0 (0x55)
                                r_tx_en    <= '1';
                                r_tx_data  <= Byte_PRE;
                                r_byte_cnt <= to_unsigned(1, C_CNT_WIDTH);
                                r_state    <= ST_PREAMBLE;
                            else
                                r_tx_en   <= '0';
                                r_tx_data <= (others => '0');
                            end if;

                        when ST_PREAMBLE =>
                            r_tx_en <= '1';
                            r_tx_er <= '0';
                            if r_byte_cnt = C_PRE_LAST then
                                -- Load 8th byte: SFD (0xD5)
                                r_tx_data  <= Byte_SFD;
                                r_byte_cnt <= (others => '0');
                                r_state    <= ST_PAYLOAD;
                            else
                                -- Load Preamble Bytes 1..6 (0x55)
                                r_tx_data  <= Byte_PRE;
                                r_byte_cnt <= r_byte_cnt + 1;
                            end if;

                        when ST_PAYLOAD =>
                            if s_axis_tvalid = '1' then
                                r_tx_en   <= '1';
                                r_tx_er   <= '0';
                                r_tx_data <= s_axis_tdata;

                                if s_axis_tlast = '1' then
                                    if r_byte_cnt < C_PAD_LAST then
                                        -- Frame shorter than minimum -> pad with zeros
                                        r_byte_cnt <= r_byte_cnt + 1;
                                        r_state    <= ST_PAD;
                                    else
                                        -- Minimum length already met -> append 4-byte FCS
                                        r_byte_cnt <= (others => '0');
                                        r_state    <= ST_FCS;
                                    end if;
                                else
                                    -- Saturate byte counter at C_PAD_LAST (supports Jumbo frames)
                                    if r_byte_cnt < C_PAD_LAST then
                                        r_byte_cnt <= r_byte_cnt + 1;
                                    end if;
                                end if;
                            else
                                -- Underrun: upstream dropped tvalid mid-frame! Signal TX_ER and abort
                                r_tx_en       <= '1';
                                r_tx_er       <= '1';
                                r_tx_data     <= (others => '0');
                                r_tx_underrun <= '1';
                                r_byte_cnt    <= (others => '0');
                                r_state       <= ST_IFG;
                            end if;

                        when ST_PAD =>
                            r_tx_en   <= '1';
                            r_tx_er   <= '0';
                            r_tx_data <= x"00";

                            if r_byte_cnt >= C_PAD_LAST then
                                r_byte_cnt <= (others => '0');
                                r_state    <= ST_FCS;
                            else
                                r_byte_cnt <= r_byte_cnt + 1;
                            end if;

                        when ST_FCS =>
                            r_tx_en <= '1';
                            r_tx_er <= '0';

                            if r_byte_cnt = to_unsigned(0, C_CNT_WIDTH) then
                                -- Latch completed CRC (includes last payload/pad byte!)
                                r_tx_data  <= s_crc_val(7 downto 0);   -- FCS Byte 0
                                r_fcs_buf  <= s_crc_val(31 downto 8);  -- Store FCS Bytes 3..1
                                r_byte_cnt <= to_unsigned(1, C_CNT_WIDTH);
                            elsif r_byte_cnt = to_unsigned(1, C_CNT_WIDTH) then
                                r_tx_data  <= r_fcs_buf(7 downto 0);   -- FCS Byte 1
                                r_byte_cnt <= to_unsigned(2, C_CNT_WIDTH);
                            elsif r_byte_cnt = to_unsigned(2, C_CNT_WIDTH) then
                                r_tx_data  <= r_fcs_buf(15 downto 8);  -- FCS Byte 2
                                r_byte_cnt <= to_unsigned(3, C_CNT_WIDTH);
                            else
                                r_tx_data     <= r_fcs_buf(23 downto 16); -- FCS Byte 3
                                r_byte_cnt    <= (others => '0');
                                r_tx_pkt_done <= '1';
                                r_state       <= ST_IFG;
                            end if;

                        when ST_IFG =>
                            -- First tick here lets rgmii_tx sample FCS Byte 3 while loading IFG Byte 0
                            r_tx_en   <= '0';
                            r_tx_er   <= '0';
                            r_tx_data <= (others => '0');

                            if r_byte_cnt >= C_IFG_LAST then
                                r_byte_cnt <= (others => '0');
                                r_state    <= ST_IDLE;
                            else
                                r_byte_cnt <= r_byte_cnt + 1;
                            end if;

                    end case;
                end if;
            end if;
        end if;
    end process p_tx_fsm;

    o_tx_en       <= r_tx_en;
    o_tx_er       <= r_tx_er;
    o_tx_data     <= r_tx_data;
    o_tx_pkt_done <= r_tx_pkt_done;
    o_tx_underrun <= r_tx_underrun;

end architecture rtl;