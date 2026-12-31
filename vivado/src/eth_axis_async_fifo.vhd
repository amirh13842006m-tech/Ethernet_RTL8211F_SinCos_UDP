--------------------------------------------------------------------------------
-- Module Name : eth_axis_async_fifo
-- Description : Packet-Mode Store-and-Forward Asynchronous AXI4-Stream FIFO
--               for safe RX-to-TX / RX-to-System clock domain crossing.
--
--               Key features (Xilinx UG901 / UG949 compliant):
--                 - Infers 1x Xilinx RAMB18E1 (default 2048 x 9-bit)
--                 - Automatically DROPS bad frames (s_axis_tuser = '1') or
--                   overflowed frames via write-pointer rollback
--                 - Commits only complete, CRC-valid frames across CDC using
--                   a 1-bit Req/Ack toggle handshake (zero multi-bit Gray jump bugs!)
--                 - Returns rd_ptr to write side via +1 Gray-code synchronizer
--                 - Zero-bubble 1 byte/clock throughput on read side (1 Gbps line rate)
--                 - Clock-only sensitivity lists, Active-High sync resets,
--                   zero custom functions, zero booleans.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity eth_axis_async_fifo is
    generic (
        G_ADDR_WIDTH : integer range 8 to 14 := 11 -- Depth = 2^11 = 2048 bytes (fits 1522B frame in 1 RAMB18E1)
    );
    port (
        -- Write Domain (connect to eth_mac_rx in i_rx_clk domain)
        i_wr_clk      : in  std_logic;
        i_wr_rst      : in  std_logic;                    -- Active-High sync reset in i_wr_clk domain
        s_axis_tdata  : in  std_logic_vector(7 downto 0);
        s_axis_tvalid : in  std_logic;
        s_axis_tlast  : in  std_logic;
        s_axis_tuser  : in  std_logic;                    -- '0'=GOOD frame (commit), '1'=BAD frame (drop!)
        o_wr_drop_ovf : out std_logic;                    -- 1-cycle pulse if frame dropped due to FIFO full

        -- Read Domain (connect to i_tx_clk 125 MHz or i_sys_clk domain)
        i_rd_clk      : in  std_logic;
        i_rd_rst      : in  std_logic;                    -- Active-High sync reset in i_rd_clk domain
        m_axis_tdata  : out std_logic_vector(7 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tlast  : out std_logic;
        m_axis_tready : in  std_logic
    );
end entity eth_axis_async_fifo;

architecture rtl of eth_axis_async_fifo is

    constant C_DEPTH : positive := 2 ** G_ADDR_WIDTH;

    -- Simple Dual-Port BRAM array: bit 8 = tlast, bits 7:0 = tdata
    type t_mem is array (0 to C_DEPTH - 1) of std_logic_vector(8 downto 0);
    signal r_mem : t_mem := (others => (others => '0'));

    -- Write domain pointers (extra MSB for full/empty distinction)
    signal r_wr_ptr_commit   : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_wr_ptr_spec     : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_pkt_ovf         : std_logic := '0';
    signal r_wr_drop_ovf     : std_logic := '0';

    -- Write -> Read atomic commit handshake (1-bit toggle CDC; payload held static until ACK)
    signal r_wr_ptr_sent     : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_wr_commit_req   : std_logic := '0';
    signal r_rd_req_meta     : std_logic := '0';
    signal r_rd_req_sync     : std_logic := '0';
    signal r_rd_req_prev     : std_logic := '0';
    signal r_rd_commit_ack   : std_logic := '0';
    signal r_wr_ack_meta     : std_logic := '0';
    signal r_wr_ack_sync     : std_logic := '0';

    -- Read domain pointers & Read -> Write +1 Gray-code CDC
    signal r_rd_wr_ptr       : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_rd_ptr          : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_rd_gray         : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_wr_rd_gray_meta : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');
    signal r_wr_rd_gray_sync : unsigned(G_ADDR_WIDTH downto 0) := (others => '0');

    -- BRAM output register (NO reset -> clean Xilinx RAMB18E1 inference per UG901)
    signal r_rd_bram_q       : std_logic_vector(8 downto 0) := (others => '0');
    signal r_out_valid       : std_logic := '0';

    -- Combinational write/read control helpers
    signal s_rd_advance      : std_logic;
    signal s_rd_has_data     : std_logic;
    signal s_bram_rd_en      : std_logic;
    signal s_wr_en           : std_logic;
    signal s_wr_full         : std_logic;
    signal s_rd_bin_in_wr    : unsigned(G_ADDR_WIDTH downto 0);

    attribute RAM_STYLE     : string;
    attribute RAM_STYLE     of r_mem             : signal is "block";

    attribute ASYNC_REG     : string;
    attribute SHREG_EXTRACT : string;
    attribute ASYNC_REG     of r_rd_req_meta     : signal is "TRUE";
    attribute ASYNC_REG     of r_rd_req_sync     : signal is "TRUE";
    attribute ASYNC_REG     of r_wr_ack_meta     : signal is "TRUE";
    attribute ASYNC_REG     of r_wr_ack_sync     : signal is "TRUE";
    attribute ASYNC_REG     of r_wr_rd_gray_meta : signal is "TRUE";
    attribute ASYNC_REG     of r_wr_rd_gray_sync : signal is "TRUE";
    attribute SHREG_EXTRACT of r_rd_req_meta     : signal is "NO";
    attribute SHREG_EXTRACT of r_rd_req_sync     : signal is "NO";
    attribute SHREG_EXTRACT of r_wr_ack_meta     : signal is "NO";
    attribute SHREG_EXTRACT of r_wr_ack_sync     : signal is "NO";
    attribute SHREG_EXTRACT of r_wr_rd_gray_meta : signal is "NO";
    attribute SHREG_EXTRACT of r_wr_rd_gray_sync : signal is "NO";

begin

    ----------------------------------------------------------------------------
    -- WRITE CLOCK DOMAIN (i_wr_clk = i_rx_clk)
    ----------------------------------------------------------------------------

    -- Synchronize +1 Gray rd_ptr and 1-bit commit ACK into write domain
    p_wr_cdc_in : process(i_wr_clk)
    begin
        if rising_edge(i_wr_clk) then
            if i_wr_rst = '1' then
                r_wr_rd_gray_meta <= (others => '0');
                r_wr_rd_gray_sync <= (others => '0');
                r_wr_ack_meta     <= '0';
                r_wr_ack_sync     <= '0';
            else
                r_wr_rd_gray_meta <= r_rd_gray;
                r_wr_rd_gray_sync <= r_wr_rd_gray_meta;
                r_wr_ack_meta     <= r_rd_commit_ack;
                r_wr_ack_sync     <= r_wr_ack_meta;
            end if;
        end if;
    end process p_wr_cdc_in;

    -- Gray-to-binary conversion of synchronized read pointer
    p_gray2bin : process(r_wr_rd_gray_sync)
        variable v_bin : unsigned(G_ADDR_WIDTH downto 0);
    begin
        v_bin(G_ADDR_WIDTH) := r_wr_rd_gray_sync(G_ADDR_WIDTH);
        for i in G_ADDR_WIDTH - 1 downto 0 loop
            v_bin(i) := v_bin(i + 1) xor r_wr_rd_gray_sync(i);
        end loop;
        s_rd_bin_in_wr <= v_bin;
    end process p_gray2bin;

    -- Full detection against speculative write pointer
    s_wr_full <= '1' when (r_wr_ptr_spec(G_ADDR_WIDTH) /= s_rd_bin_in_wr(G_ADDR_WIDTH)) and
                          (r_wr_ptr_spec(G_ADDR_WIDTH - 1 downto 0) = s_rd_bin_in_wr(G_ADDR_WIDTH - 1 downto 0))
                     else '0';

    s_wr_en <= '1' when (s_axis_tvalid = '1') and (s_wr_full = '0') and (r_pkt_ovf = '0') else '0';

    -- Dedicated BRAM write port (no reset -> clean UG901 RAMB18E1 inference)
    p_bram_wr : process(i_wr_clk)
    begin
        if rising_edge(i_wr_clk) then
            if s_wr_en = '1' then
                r_mem(to_integer(r_wr_ptr_spec(G_ADDR_WIDTH - 1 downto 0))) <= s_axis_tlast & s_axis_tdata;
            end if;
        end if;
    end process p_bram_wr;

    -- Speculative write, packet commit/rollback, and atomic Req/Ack sender
    p_wr_ctrl : process(i_wr_clk)
        variable v_next_spec : unsigned(G_ADDR_WIDTH downto 0);
    begin
        if rising_edge(i_wr_clk) then
            if i_wr_rst = '1' then
                r_wr_ptr_commit <= (others => '0');
                r_wr_ptr_spec   <= (others => '0');
                r_wr_ptr_sent   <= (others => '0');
                r_wr_commit_req <= '0';
                r_pkt_ovf       <= '0';
                r_wr_drop_ovf   <= '0';
            else
                r_wr_drop_ovf <= '0';

                if s_axis_tvalid = '1' then
                    if s_wr_full = '1' then
                        -- FIFO full mid-packet -> mark overflow and rollback on tlast
                        r_pkt_ovf <= '1';
                        if s_axis_tlast = '1' then
                            r_wr_ptr_spec <= r_wr_ptr_commit;
                            r_pkt_ovf     <= '0';
                            r_wr_drop_ovf <= '1';
                        end if;
                    elsif r_pkt_ovf = '1' then
                        -- Draining remainder of an already-overflowed packet
                        if s_axis_tlast = '1' then
                            r_wr_ptr_spec <= r_wr_ptr_commit;
                            r_pkt_ovf     <= '0';
                            r_wr_drop_ovf <= '1';
                        end if;
                    else
                        -- Normal byte written to BRAM at r_wr_ptr_spec
                        v_next_spec := r_wr_ptr_spec + 1;
                        if s_axis_tlast = '1' then
                            if s_axis_tuser = '0' then
                                -- GOOD CRC frame -> commit!
                                r_wr_ptr_commit <= v_next_spec;
                                r_wr_ptr_spec   <= v_next_spec;
                            else
                                -- BAD CRC/error frame -> rollback speculative pointer (silent drop!)
                                r_wr_ptr_spec <= r_wr_ptr_commit;
                            end if;
                        else
                            r_wr_ptr_spec <= v_next_spec;
                        end if;
                    end if;
                end if;

                -- Send latest committed pointer whenever previous CDC handshake is ACKed
                if (r_wr_ptr_commit /= r_wr_ptr_sent) and (r_wr_commit_req = r_wr_ack_sync) then
                    r_wr_ptr_sent   <= r_wr_ptr_commit;
                    r_wr_commit_req <= not r_wr_commit_req;
                end if;
            end if;
        end if;
    end process p_wr_ctrl;

    o_wr_drop_ovf <= r_wr_drop_ovf;

    ----------------------------------------------------------------------------
    -- READ CLOCK DOMAIN (i_rd_clk = i_tx_clk / i_sys_clk)
    ----------------------------------------------------------------------------

    -- Receive atomic commit pointer via 1-bit toggle handshake
    p_rd_cdc_in : process(i_rd_clk)
    begin
        if rising_edge(i_rd_clk) then
            if i_rd_rst = '1' then
                r_rd_req_meta   <= '0';
                r_rd_req_sync   <= '0';
                r_rd_req_prev   <= '0';
                r_rd_commit_ack <= '0';
                r_rd_wr_ptr     <= (others => '0');
            else
                r_rd_req_meta <= r_wr_commit_req;
                r_rd_req_sync <= r_rd_req_meta;
                r_rd_req_prev <= r_rd_req_sync;

                if r_rd_req_sync /= r_rd_req_prev then
                    -- r_wr_ptr_sent is guaranteed static for >= 2 clock cycles -> safe capture!
                    r_rd_wr_ptr     <= r_wr_ptr_sent;
                    r_rd_commit_ack <= r_rd_req_sync;
                end if;
            end if;
        end if;
    end process p_rd_cdc_in;

    -- Zero-bubble FWFT BRAM read enable
    s_rd_advance  <= '1' when (r_out_valid = '0') or (m_axis_tready = '1') else '0';
    s_rd_has_data <= '1' when (r_rd_ptr /= r_rd_wr_ptr) else '0';
    s_bram_rd_en  <= s_rd_advance and s_rd_has_data;

    -- Dedicated BRAM read port (no reset -> clean UG901 RAMB18E1 ENARDEN inference)
    p_bram_rd : process(i_rd_clk)
    begin
        if rising_edge(i_rd_clk) then
            if s_bram_rd_en = '1' then
                r_rd_bram_q <= r_mem(to_integer(r_rd_ptr(G_ADDR_WIDTH - 1 downto 0)));
            end if;
        end if;
    end process p_bram_rd;

    -- Read pointer & +1 Gray code generator (strictly +1 increments -> 1-bit Gray transitions)
    p_rd_ctrl : process(i_rd_clk)
        variable v_next_rd : unsigned(G_ADDR_WIDTH downto 0);
    begin
        if rising_edge(i_rd_clk) then
            if i_rd_rst = '1' then
                r_rd_ptr    <= (others => '0');
                r_rd_gray   <= (others => '0');
                r_out_valid <= '0';
            else
                if s_rd_advance = '1' then
                    if s_rd_has_data = '1' then
                        v_next_rd   := r_rd_ptr + 1;
                        r_rd_ptr    <= v_next_rd;
                        r_rd_gray   <= v_next_rd xor ('0' & v_next_rd(G_ADDR_WIDTH downto 1));
                        r_out_valid <= '1';
                    else
                        r_out_valid <= '0';
                    end if;
                end if;
            end if;
        end if;
    end process p_rd_ctrl;

    m_axis_tvalid <= r_out_valid;
    m_axis_tdata  <= r_rd_bram_q(7 downto 0);
    m_axis_tlast  <= r_rd_bram_q(8);

end architecture rtl;