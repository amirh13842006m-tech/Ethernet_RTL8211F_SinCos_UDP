--------------------------------------------------------------------------------
-- Module Name : mdio_master
-- Description : Generic IEEE 802.3 Clause 22 MDIO/MDC Master Controller.
--               Compliant with Xilinx UG949/UG901:
--                 - Clock-only process sensitivity lists
--                 - Active-High synchronous reset
--                 - Zero custom functions, zero booleans
--                 - Standard Xilinx tri-state interface (i/o/t) for IOBUF
--
--               Timing compliance (RTL8211F Table 57):
--                 - Drives MDIO on MDC falling edge (huge setup/hold margin)
--                 - Samples MDIO 1 sys_clk before next MDC rising edge
--                   (satisfies t6 max = 300 ns with wide margin at <= 2 MHz)
--                 - Checks PHY Read Turnaround (TA2 = '0') -> o_ack_err
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity mdio_master is
    generic (
        G_CLK_FREQ_HZ : positive := 100_000_000; -- System clock frequency in Hz
        G_MDC_FREQ_HZ : positive := 2_000_000    -- Target MDC clock frequency in Hz (IEEE max 2.5 MHz)
    );
    port (
        i_clk      : in  std_logic;                     -- System clock
        i_rst      : in  std_logic;                     -- Active-High synchronous reset

        -- Command Interface
        i_start    : in  std_logic;                     -- Assert '1' to start transaction (accepted when o_busy = '0')
        i_wr_rd_n  : in  std_logic;                     -- '1' = Write, '0' = Read
        i_phy_addr : in  std_logic_vector(4 downto 0);  -- 5-bit PHY address (0 = broadcast on RTL8211F)
        i_reg_addr : in  std_logic_vector(4 downto 0);  -- 5-bit Register address (0..31)
        i_wdata    : in  std_logic_vector(15 downto 0); -- 16-bit write data

        -- Status & Read Data Outputs
        o_rdata    : out std_logic_vector(15 downto 0); -- 16-bit read data (latched on read completion)
        o_busy     : out std_logic;                     -- '1' while transaction is in progress
        o_done     : out std_logic;                     -- 1-cycle pulse when transaction completes
        o_ack_err  : out std_logic;                     -- '1' if PHY failed to drive '0' on Read TA2

        -- Physical MDIO / MDC Interface (connect MDIO triplet to Xilinx IOBUF)
        o_mdc      : out std_logic;                     -- Management Data Clock output
        i_mdio_i   : in  std_logic;                     -- MDIO input from IOBUF.O
        o_mdio_o   : out std_logic;                     -- MDIO output to IOBUF.I
        o_mdio_t   : out std_logic                      -- MDIO tri-state to IOBUF.T ('1' = High-Z/In, '0' = Drive)
    );
end entity mdio_master;

architecture rtl of mdio_master is

    -- Half-period cycle count (rounded up so actual MDC <= G_MDC_FREQ_HZ, min 2 cycles)
    constant C_HALF_PERIOD_RAW : positive := integer(ceil(real(G_CLK_FREQ_HZ) / (2.0 * real(G_MDC_FREQ_HZ))));
    constant C_HALF_PERIOD     : positive := integer(
        0.5 * (real(C_HALF_PERIOD_RAW) + 2.0 + abs(real(C_HALF_PERIOD_RAW) - 2.0))
    );
    constant C_CLK_CNT_WIDTH   : positive := integer(ceil(log2(real(C_HALF_PERIOD + 1))));
    constant C_HALF_LIMIT      : unsigned(C_CLK_CNT_WIDTH - 1 downto 0) := to_unsigned(C_HALF_PERIOD - 1, C_CLK_CNT_WIDTH);

    -- Frame bit positions (64 total MDC rising edges: 0..63)
    --   0..31 : 32-bit Preamble (all '1')
    --  32..33 : Start of Frame ("01")
    --  34..35 : OP ("01" = Write, "10" = Read)
    --  36..40 : PHYAD[4:0]
    --  41..45 : REGAD[4:0]
    --  46..47 : TA ("10" for Write, "Z0" for Read)
    --  48..63 : DATA[15:0]
    constant C_BIT_LAST_REGAD  : unsigned(5 downto 0) := to_unsigned(45, 6);
    constant C_BIT_TA2         : unsigned(5 downto 0) := to_unsigned(47, 6);
    constant C_BIT_DATA_START  : unsigned(5 downto 0) := to_unsigned(48, 6);
    constant C_BIT_LAST        : unsigned(5 downto 0) := to_unsigned(63, 6);

    type t_state is (ST_IDLE, ST_MDC_LOW, ST_MDC_HIGH, ST_STOP);

    signal r_state        : t_state := ST_IDLE;
    signal r_clk_cnt      : unsigned(C_CLK_CNT_WIDTH - 1 downto 0) := (others => '0');
    signal r_bit_cnt      : unsigned(5 downto 0) := (others => '0');

    signal r_wr_rd_n      : std_logic := '0';
    signal r_tx_shift     : std_logic_vector(63 downto 0) := (others => '1');
    signal r_rx_shift     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_rdata        : std_logic_vector(15 downto 0) := (others => '0');

    signal r_mdc          : std_logic := '0';
    signal r_mdio_o       : std_logic := '1';
    signal r_mdio_t       : std_logic := '1';
    signal r_busy         : std_logic := '0';
    signal r_done         : std_logic := '0';
    signal r_ack_err      : std_logic := '0';

    -- 2-FF input synchronizer for external asynchronous MDIO input pin
    signal r_mdio_in_meta : std_logic := '1';
    signal r_mdio_in_sync : std_logic := '1';

    attribute ASYNC_REG     : string;
    attribute SHREG_EXTRACT : string;
    attribute ASYNC_REG     of r_mdio_in_meta : signal is "TRUE";
    attribute ASYNC_REG     of r_mdio_in_sync : signal is "TRUE";
    attribute SHREG_EXTRACT of r_mdio_in_meta : signal is "NO";
    attribute SHREG_EXTRACT of r_mdio_in_sync : signal is "NO";

begin

    -- Synchronize external MDIO input pin into i_clk domain (clock-only sensitivity)
    p_mdio_in_sync : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_mdio_in_meta <= '1';
                r_mdio_in_sync <= '1';
            else
                r_mdio_in_meta <= i_mdio_i;
                r_mdio_in_sync <= r_mdio_in_meta;
            end if;
        end if;
    end process p_mdio_in_sync;

    -- Main Clause 22 MDIO Master FSM (clock-only sensitivity, Active-High sync reset)
    p_mdio_fsm : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_state    <= ST_IDLE;
                r_clk_cnt  <= (others => '0');
                r_bit_cnt  <= (others => '0');
                r_wr_rd_n  <= '0';
                r_tx_shift <= (others => '1');
                r_rx_shift <= (others => '0');
                r_rdata    <= (others => '0');
                r_mdc      <= '0';
                r_mdio_o   <= '1';
                r_mdio_t   <= '1';
                r_busy     <= '0';
                r_done     <= '0';
                r_ack_err  <= '0';
            else
                r_done <= '0'; -- Default 1-cycle pulse

                case r_state is

                    when ST_IDLE =>
                        r_mdc    <= '0';
                        r_mdio_o <= '1';
                        r_mdio_t <= '1';
                        r_busy   <= '0';

                        if i_start = '1' then
                            r_wr_rd_n  <= i_wr_rd_n;
                            r_clk_cnt  <= (others => '0');
                            r_bit_cnt  <= (others => '0');
                            r_rx_shift <= (others => '0');
                            r_ack_err  <= '0';

                            -- Assemble 64-bit IEEE 802.3 Clause 22 management frame
                            if i_wr_rd_n = '1' then
                                -- Write: Preamble(32) & ST("01") & OP("01") & PHYAD(5) & REGAD(5) & TA("10") & WDATA(16)
                                r_tx_shift <= x"FFFFFFFF" & "01" & "01" & i_phy_addr & i_reg_addr & "10" & i_wdata;
                            else
                                -- Read:  Preamble(32) & ST("01") & OP("10") & PHYAD(5) & REGAD(5) & TA(ZZ) & RDATA(Z)
                                r_tx_shift <= x"FFFFFFFF" & "01" & "10" & i_phy_addr & i_reg_addr & "11" & x"FFFF";
                            end if;

                            r_mdio_o <= '1'; -- First Preamble bit
                            r_mdio_t <= '0'; -- Drive MDIO bus
                            r_busy   <= '1';
                            r_state  <= ST_MDC_LOW;
                        end if;

                    when ST_MDC_LOW =>
                        r_mdc <= '0';

                        if r_clk_cnt >= C_HALF_LIMIT then
                            r_clk_cnt <= (others => '0');
                            r_mdc     <= '1'; -- Assert MDC rising edge

                            -- For Read transactions, sample synchronized MDIO right before MDC rising edge
                            if r_wr_rd_n = '0' then
                                if r_bit_cnt = C_BIT_TA2 then
                                    -- PHY must drive '0' during TA2; '1' indicates missing ACK / bus fault
                                    r_ack_err <= r_mdio_in_sync;
                                elsif r_bit_cnt >= C_BIT_DATA_START then
                                    -- Capture 16 data bits MSB-first (bits 48..63)
                                    r_rx_shift <= r_rx_shift(14 downto 0) & r_mdio_in_sync;
                                end if;
                            end if;

                            r_state <= ST_MDC_HIGH;
                        else
                            r_clk_cnt <= r_clk_cnt + 1;
                        end if;

                    when ST_MDC_HIGH =>
                        r_mdc <= '1';

                        if r_clk_cnt >= C_HALF_LIMIT then
                            r_clk_cnt <= (others => '0');
                            r_mdc     <= '0'; -- Assert MDC falling edge

                            if r_bit_cnt = C_BIT_LAST then
                                -- All 64 MDC cycles completed; release MDIO bus
                                r_mdio_o <= '1';
                                r_mdio_t <= '1';
                                r_state  <= ST_STOP;
                            else
                                -- Shift out next TX bit on MDC falling edge
                                r_tx_shift <= r_tx_shift(62 downto 0) & '1';
                                r_mdio_o   <= r_tx_shift(62);

                                -- Release MDIO to High-Z after REGAD[0] (bit 45) for Read transactions
                                if (r_wr_rd_n = '0') and (r_bit_cnt >= C_BIT_LAST_REGAD) then
                                    r_mdio_t <= '1';
                                else
                                    r_mdio_t <= '0';
                                end if;

                                r_bit_cnt <= r_bit_cnt + 1;
                                r_state   <= ST_MDC_LOW;
                            end if;
                        else
                            r_clk_cnt <= r_clk_cnt + 1;
                        end if;

                    when ST_STOP =>
                        -- Guarantee full MDC low pulse width (t2) before next transaction
                        r_mdc    <= '0';
                        r_mdio_o <= '1';
                        r_mdio_t <= '1';

                        if r_clk_cnt >= C_HALF_LIMIT then
                            r_clk_cnt <= (others => '0');
                            if r_wr_rd_n = '0' then
                                r_rdata <= r_rx_shift;
                            end if;
                            r_done  <= '1';
                            r_busy  <= '0';
                            r_state <= ST_IDLE;
                        else
                            r_clk_cnt <= r_clk_cnt + 1;
                        end if;

                end case;
            end if;
        end if;
    end process p_mdio_fsm;

    o_rdata   <= r_rdata;
    o_busy    <= r_busy;
    o_done    <= r_done;
    o_ack_err <= r_ack_err;
    o_mdc     <= r_mdc;
    o_mdio_o  <= r_mdio_o;
    o_mdio_t  <= r_mdio_t;

end architecture rtl;