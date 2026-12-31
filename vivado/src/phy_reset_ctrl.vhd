--------------------------------------------------------------------------------
-- Module Name : phy_reset_ctrl
-- Description : Generic Ethernet PHY Hardware Reset Sequencer (Xilinx UG949).
--               Clock-only sensitivity list with Active-High synchronous reset.
--               Uses ieee.math_real constants for overflow-safe cycle counts.
--
--               RTL8211F(I)/RTL8211FD(I) Datasheet Section 7.17 requirements:
--                 - Min PHYRSTB low duration : 10 ms (Default: 15 ms)
--                 - Min post-reset wait      : 30 ms (Default: 35 ms)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity phy_reset_ctrl is
    generic (
        G_CLK_FREQ_HZ    : positive             := 100_000_000; -- System clock frequency in Hz
        G_RST_ASSERT_US  : positive             := 15_000;      -- Reset assert time in us (>= 10,000 for RTL8211F)
        G_POST_WAIT_US   : positive             := 35_000;      -- Post-reset wait time in us (>= 30,000 for RTL8211F)
        G_PHY_RST_ACTIVE : integer range 0 to 1 := 0            -- PHY pin polarity: 0 = Active-Low (PHYRSTB), 1 = Active-High
    );
    port (
        i_clk        : in  std_logic; -- System clock (from Clocking Wizard)
        i_sys_rst    : in  std_logic; -- Active-High synchronous reset in i_clk domain
        i_reinit_req : in  std_logic; -- Synchronous Active-High request to re-trigger PHY reset
        o_phy_rst    : out std_logic; -- Registered PHY reset pin output (connect to PHYRSTB)
        o_phy_ready  : out std_logic  -- Registered '1' when PHY is out of reset and settled
    );
end entity phy_reset_ctrl;

architecture rtl of phy_reset_ctrl is

    constant C_PHY_ACT_VEC      : unsigned(0 downto 0) := to_unsigned(G_PHY_RST_ACTIVE, 1);
    constant C_PHY_RST_ASSERT   : std_logic := C_PHY_ACT_VEC(0);
    constant C_PHY_RST_DEASSERT : std_logic := not C_PHY_RST_ASSERT;

    -- Elaboration-time cycle and bit-width calculations using ieee.math_real
    constant C_ASSERT_CYCLES : positive := integer(ceil((real(G_CLK_FREQ_HZ) * real(G_RST_ASSERT_US)) / 1.0e6));
    constant C_WAIT_CYCLES   : positive := integer(ceil((real(G_CLK_FREQ_HZ) * real(G_POST_WAIT_US))  / 1.0e6));
    constant C_MAX_CYCLES    : positive := integer(
        0.5 * (real(C_ASSERT_CYCLES) + real(C_WAIT_CYCLES) +
               abs(real(C_ASSERT_CYCLES) - real(C_WAIT_CYCLES)))
    );
    constant C_CNT_WIDTH     : positive := integer(ceil(log2(real(C_MAX_CYCLES + 1))));

    constant C_ASSERT_LIMIT  : unsigned(C_CNT_WIDTH - 1 downto 0) := to_unsigned(C_ASSERT_CYCLES - 1, C_CNT_WIDTH);
    constant C_WAIT_LIMIT    : unsigned(C_CNT_WIDTH - 1 downto 0) := to_unsigned(C_WAIT_CYCLES - 1, C_CNT_WIDTH);

    type t_state is (ST_RST_ASSERT, ST_POST_WAIT, ST_READY);

    signal r_state     : t_state := ST_RST_ASSERT;
    signal r_cnt       : unsigned(C_CNT_WIDTH - 1 downto 0) := (others => '0');
    signal r_phy_rst   : std_logic := C_PHY_RST_ASSERT;
    signal r_phy_ready : std_logic := '0';

begin

    -- Main PHY reset FSM (clock-only sensitivity list, Active-High sync reset -> Xilinx FDRE/FDSE)
    p_fsm : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_sys_rst = '1' then
                r_state     <= ST_RST_ASSERT;
                r_cnt       <= (others => '0');
                r_phy_rst   <= C_PHY_RST_ASSERT;
                r_phy_ready <= '0';
            else
                case r_state is

                    when ST_RST_ASSERT =>
                        r_phy_rst   <= C_PHY_RST_ASSERT;
                        r_phy_ready <= '0';

                        if i_reinit_req = '1' then
                            r_cnt <= (others => '0');
                        elsif r_cnt >= C_ASSERT_LIMIT then
                            r_cnt     <= (others => '0');
                            r_phy_rst <= C_PHY_RST_DEASSERT;
                            r_state   <= ST_POST_WAIT;
                        else
                            r_cnt <= r_cnt + 1;
                        end if;

                    when ST_POST_WAIT =>
                        r_phy_rst   <= C_PHY_RST_DEASSERT;
                        r_phy_ready <= '0';

                        if i_reinit_req = '1' then
                            r_cnt     <= (others => '0');
                            r_phy_rst <= C_PHY_RST_ASSERT;
                            r_state   <= ST_RST_ASSERT;
                        elsif r_cnt >= C_WAIT_LIMIT then
                            r_cnt       <= (others => '0');
                            r_phy_ready <= '1';
                            r_state     <= ST_READY;
                        else
                            r_cnt <= r_cnt + 1;
                        end if;

                    when ST_READY =>
                        r_phy_rst   <= C_PHY_RST_DEASSERT;
                        r_phy_ready <= '1';

                        if i_reinit_req = '1' then
                            r_cnt       <= (others => '0');
                            r_phy_rst   <= C_PHY_RST_ASSERT;
                            r_phy_ready <= '0';
                            r_state     <= ST_RST_ASSERT;
                        end if;

                end case;
            end if;
        end if;
    end process p_fsm;

    o_phy_rst   <= r_phy_rst;
    o_phy_ready <= r_phy_ready;

end architecture rtl;