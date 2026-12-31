--------------------------------------------------------------------------------
-- Module Name : eth_axis_tx_arbiter
-- Description : Packet-Aware 2-to-1 AXI4-Stream Arbiter for sharing eth_mac_tx
--               between Port 0 (ARP/Ping, higher priority) and Port 1 (UDP TX).
--               Locks grant until tlast='1' to guarantee atomic Ethernet frames.
--               Zero combinational tvalid->tready paths, zero variables.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

entity eth_axis_tx_arbiter is
    port (
        i_clk          : in  std_logic;
        i_rst          : in  std_logic; -- Active-High synchronous reset

        -- Slave Port 0 (Higher Priority: ARP / ICMP Ping Responder)
        s0_axis_tdata  : in  std_logic_vector(7 downto 0);
        s0_axis_tvalid : in  std_logic;
        s0_axis_tlast  : in  std_logic;
        s0_axis_tready : out std_logic;

        -- Slave Port 1 (UDP TX)
        s1_axis_tdata  : in  std_logic_vector(7 downto 0);
        s1_axis_tvalid : in  std_logic;
        s1_axis_tlast  : in  std_logic;
        s1_axis_tready : out std_logic;

        -- Merged Master Port (to eth_mac_tx)
        m_axis_tdata   : out std_logic_vector(7 downto 0);
        m_axis_tvalid  : out std_logic;
        m_axis_tlast   : out std_logic;
        m_axis_tready  : in  std_logic
    );
end entity eth_axis_tx_arbiter;

architecture rtl of eth_axis_tx_arbiter is

    type t_state is (ST_IDLE, ST_GRANT_0, ST_GRANT_1);
    signal r_state : t_state := ST_IDLE;

begin

    -- Registered grant FSM (clock-only sensitivity, zero variables)
    p_arb : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_state <= ST_IDLE;
            else
                case r_state is
                    when ST_IDLE =>
                        if s0_axis_tvalid = '1' then
                            r_state <= ST_GRANT_0;
                        elsif s1_axis_tvalid = '1' then
                            r_state <= ST_GRANT_1;
                        end if;

                    when ST_GRANT_0 =>
                        if (s0_axis_tvalid = '1') and (m_axis_tready = '1') and (s0_axis_tlast = '1') then
                            r_state <= ST_IDLE;
                        end if;

                    when ST_GRANT_1 =>
                        if (s1_axis_tvalid = '1') and (m_axis_tready = '1') and (s1_axis_tlast = '1') then
                            r_state <= ST_IDLE;
                        end if;
                end case;
            end if;
        end if;
    end process p_arb;

    -- Clean output muxing driven solely by registered r_state
    m_axis_tdata   <= s0_axis_tdata when r_state = ST_GRANT_0 else s1_axis_tdata;
    m_axis_tvalid  <= s0_axis_tvalid when r_state = ST_GRANT_0 else
                      s1_axis_tvalid when r_state = ST_GRANT_1 else '0';
    m_axis_tlast   <= s0_axis_tlast  when r_state = ST_GRANT_0 else
                      s1_axis_tlast  when r_state = ST_GRANT_1 else '0';
    s0_axis_tready <= m_axis_tready  when r_state = ST_GRANT_0 else '0';
    s1_axis_tready <= m_axis_tready  when r_state = ST_GRANT_1 else '0';

end architecture rtl;