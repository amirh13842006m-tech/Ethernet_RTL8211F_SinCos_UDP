--------------------------------------------------------------------------------
-- Module Name : rgmii_tx_clk_gen
-- Description : Generic RGMII Multi-Speed TX Clock Enable & DDR Clock Pattern
--               Generator running in a single 125 MHz domain (Clocking Wizard).
--               Follows Xilinx UG949/UG901: clock-only sensitivity lists and
--               Active-High synchronous reset.
--
--               Speed encoding (matches RTL8211F PHYSR Reg 26[5:4]):
--                 "00" (0) :   10 Mbps ->  2.5 MHz TXC (50.0% duty cycle, div 50)
--                 "01" (1) :  100 Mbps ->   25 MHz TXC (50.0% duty cycle, div 5)
--                 "10" (2) : 1000 Mbps ->  125 MHz TXC (50.0% duty cycle, div 1)
--                 "11"     : Reserved  -> Safe idle
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity rgmii_tx_clk_gen is
    generic (
        G_DEFAULT_SPEED : integer range 0 to 2 := 2 -- Default speed: 0 = 10M, 1 = 100M, 2 = 1000M
    );
    port (
        i_tx_clk_125m : in  std_logic;                    -- 125 MHz clock from Vivado Clocking Wizard
        i_tx_rst      : in  std_logic;                    -- Active-High synchronous reset in 125 MHz domain
        i_speed       : in  std_logic_vector(1 downto 0); -- Link speed selection (synchronized internally)
        o_tx_clk_en   : out std_logic;                    -- 1-cycle clock enable for internal TX MAC logic
        o_txc_ddr_h   : out std_logic;                    -- ODDR D1 input (output during clock high half)
        o_txc_ddr_l   : out std_logic                     -- ODDR D2 input (output during clock low half)
    );
end entity rgmii_tx_clk_gen;

architecture rtl of rgmii_tx_clk_gen is

    constant C_SPEED_10M     : std_logic_vector(1 downto 0) := "00";
    constant C_SPEED_100M    : std_logic_vector(1 downto 0) := "01";
    constant C_SPEED_1000M   : std_logic_vector(1 downto 0) := "10";
    constant C_DEFAULT_SPEED : std_logic_vector(1 downto 0) := std_logic_vector(to_unsigned(G_DEFAULT_SPEED, 2));

    constant C_DIV_100M      : positive := 5;  -- 125 MHz / 25 MHz
    constant C_DIV_10M       : positive := 50; -- 125 MHz / 2.5 MHz
    constant C_DIV_WIDTH     : positive := integer(ceil(log2(real(C_DIV_10M + 1))));

    constant C_100M_LIMIT    : unsigned(C_DIV_WIDTH - 1 downto 0) := to_unsigned(C_DIV_100M - 1, C_DIV_WIDTH);
    constant C_10M_LIMIT     : unsigned(C_DIV_WIDTH - 1 downto 0) := to_unsigned(C_DIV_10M - 1, C_DIV_WIDTH);

    -- 2-FF CDC synchronizer for speed input
    signal r_speed_meta      : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;
    signal r_speed_sync      : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;
    signal r_speed_prev      : std_logic_vector(1 downto 0) := C_DEFAULT_SPEED;

    signal r_div_cnt         : unsigned(C_DIV_WIDTH - 1 downto 0) := (others => '0');
    signal r_tx_clk_en       : std_logic := '0';
    signal r_txc_ddr_h       : std_logic := '0';
    signal r_txc_ddr_l       : std_logic := '0';

    attribute ASYNC_REG     : string;
    attribute SHREG_EXTRACT : string;
    attribute ASYNC_REG     of r_speed_meta : signal is "TRUE";
    attribute ASYNC_REG     of r_speed_sync : signal is "TRUE";
    attribute SHREG_EXTRACT of r_speed_meta : signal is "NO";
    attribute SHREG_EXTRACT of r_speed_sync : signal is "NO";

begin

    -- Synchronize speed select into 125 MHz domain (clock-only sensitivity list)
    p_speed_sync : process(i_tx_clk_125m)
    begin
        if rising_edge(i_tx_clk_125m) then
            if i_tx_rst = '1' then
                r_speed_meta <= C_DEFAULT_SPEED;
                r_speed_sync <= C_DEFAULT_SPEED;
            else
                r_speed_meta <= i_speed;
                r_speed_sync <= r_speed_meta;
            end if;
        end if;
    end process p_speed_sync;

    -- Generate exact 50% duty-cycle DDR TXC patterns and edge-aligned TX clock enable
    p_clk_gen : process(i_tx_clk_125m)
    begin
        if rising_edge(i_tx_clk_125m) then
            if i_tx_rst = '1' then
                r_speed_prev <= C_DEFAULT_SPEED;
                r_div_cnt    <= (others => '0');
                r_tx_clk_en  <= '0';
                r_txc_ddr_h  <= '0';
                r_txc_ddr_l  <= '0';
            else
                r_speed_prev <= r_speed_sync;

                -- Restart divider cleanly whenever speed changes
                if r_speed_sync /= r_speed_prev then
                    r_div_cnt   <= (others => '0');
                    r_tx_clk_en <= '0';
                    r_txc_ddr_h <= '0';
                    r_txc_ddr_l <= '0';
                else
                    case r_speed_sync is

                        -- 1000 Mbps: 125 MHz (4 ns High, 4 ns Low)
                        when C_SPEED_1000M =>
                            r_div_cnt   <= (others => '0');
                            r_tx_clk_en <= '1';
                            r_txc_ddr_h <= '1';
                            r_txc_ddr_l <= '0';

                        -- 100 Mbps: 25 MHz (5 cycles = 40 ns; 20 ns High, 20 ns Low)
                        when C_SPEED_100M =>
                            if r_div_cnt >= C_100M_LIMIT then
                                r_div_cnt   <= (others => '0');
                                r_tx_clk_en <= '1'; -- Active during cycle 0
                                r_txc_ddr_h <= '0'; -- Cycle 0: Low
                                r_txc_ddr_l <= '0';
                            else
                                r_div_cnt   <= r_div_cnt + 1;
                                r_tx_clk_en <= '0';

                                if r_div_cnt < to_unsigned(2, C_DIV_WIDTH) then
                                    -- Entering cycles 1..2: High (16 ns)
                                    r_txc_ddr_h <= '1';
                                    r_txc_ddr_l <= '1';
                                elsif r_div_cnt = to_unsigned(2, C_DIV_WIDTH) then
                                    -- Entering cycle 3: Half High (4 ns), Half Low (4 ns)
                                    r_txc_ddr_h <= '1';
                                    r_txc_ddr_l <= '0';
                                else
                                    -- Entering cycle 4: Low (8 ns)
                                    r_txc_ddr_h <= '0';
                                    r_txc_ddr_l <= '0';
                                end if;
                            end if;

                        -- 10 Mbps: 2.5 MHz (50 cycles = 400 ns; 200 ns High, 200 ns Low)
                        when C_SPEED_10M =>
                            if r_div_cnt >= C_10M_LIMIT then
                                r_div_cnt   <= (others => '0');
                                r_tx_clk_en <= '1'; -- Active during cycle 0
                                r_txc_ddr_h <= '0'; -- Cycle 0: Low (25th low cycle)
                                r_txc_ddr_l <= '0';
                            else
                                r_div_cnt   <= r_div_cnt + 1;
                                r_tx_clk_en <= '0';

                                if r_div_cnt < to_unsigned(25, C_DIV_WIDTH) then
                                    -- Entering cycles 1..25: High (200 ns)
                                    r_txc_ddr_h <= '1';
                                    r_txc_ddr_l <= '1';
                                else
                                    -- Entering cycles 26..49: Low (24 cycles + cycle 0 = 200 ns)
                                    r_txc_ddr_h <= '0';
                                    r_txc_ddr_l <= '0';
                                end if;
                            end if;

                        -- Reserved speed code: Safe idle
                        when others =>
                            r_div_cnt   <= (others => '0');
                            r_tx_clk_en <= '0';
                            r_txc_ddr_h <= '0';
                            r_txc_ddr_l <= '0';

                    end case;
                end if;
            end if;
        end if;
    end process p_clk_gen;

    o_tx_clk_en <= r_tx_clk_en;
    o_txc_ddr_h <= r_txc_ddr_h;
    o_txc_ddr_l <= r_txc_ddr_l;

end architecture rtl;