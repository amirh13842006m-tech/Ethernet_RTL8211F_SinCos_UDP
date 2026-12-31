--------------------------------------------------------------------------------
-- Module Name : phy_mdio_ctrl
-- Description : Generic PHY Management Controller built on top of mdio_master.
--               Features:
--                 1) Waits for i_phy_ready (from Block 1) before MDIO access
--                 2) Reads PHYID1 (0x02) & PHYID2 (0x03) and verifies PHY ID
--                 3) Periodically polls BMSR (0x01) & PHYSR (0x1A on RTL8211F)
--                    to report live Link Up, Duplex, Speed[1:0], and AN Done
--                 4) Provides a user Read/Write port to access ANY PHY register
--                    (including Page Select 0x1F, LED setup, EEE, Loopback)
--
--               100% Xilinx UG949/UG901 & Vivado Block Design compatible.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity phy_mdio_ctrl is
    generic (
        G_CLK_FREQ_HZ      : positive                 := 100_000_000; -- System clock freq (Hz)
        G_MDC_FREQ_HZ      : positive                 := 2_000_000;   -- MDC clock freq (Hz)
        G_PHY_ADDR         : integer range 0 to 31    := 0;           -- PHY address (0 = broadcast on RTL8211F, or 1..7)
        G_EXPECTED_PHYID1  : integer range 0 to 65535 := 16#001C#;    -- Expected PHYID1 (0x001C = Realtek OUI)
        G_STATUS_REG_ADDR  : integer range 0 to 31    := 26;          -- Vendor status reg (26 = 0x1A PHYSR on RTL8211F)
        G_POLL_ENABLE      : integer range 0 to 1     := 1;           -- 1 = Auto-poll link/speed, 0 = Manual user port only
        G_POLL_INTERVAL_US : positive                 := 100_000      -- Polling interval in us (100 ms default)
    );
    port (
        i_clk          : in  std_logic;                     -- System clock
        i_rst          : in  std_logic;                     -- Active-High synchronous reset
        i_phy_ready    : in  std_logic;                     -- From Block 1 (o_phy_ready)

        -- Arbitrary User Register Access Port (for VIO, AXI/Vitis, or custom FSM)
        i_usr_req      : in  std_logic;                     -- Pulse '1' when o_usr_busy = '0' to start access
        i_usr_wr_rd_n  : in  std_logic;                     -- '1' = Write, '0' = Read
        i_usr_reg_addr : in  std_logic_vector(4 downto 0);  -- Target register address (0..31)
        i_usr_wdata    : in  std_logic_vector(15 downto 0); -- Data to write
        o_usr_rdata    : out std_logic_vector(15 downto 0); -- Read data result
        o_usr_busy     : out std_logic;                     -- '1' when controller cannot accept a new user request
        o_usr_done     : out std_logic;                     -- 1-cycle pulse when user access completes
        o_usr_ack_err  : out std_logic;                     -- '1' if Read ACK failed during user access

        -- Live PHY Identification & Link Status Outputs
        o_phy_id1      : out std_logic_vector(15 downto 0); -- Last read PHYID1 (0x001C for RTL8211F)
        o_phy_id2      : out std_logic_vector(15 downto 0); -- Last read PHYID2 (0xC916 for RTL8211F)
        o_phy_id_ok    : out std_logic;                     -- '1' when PHYID1 matches G_EXPECTED_PHYID1 with valid ACK
        o_aneg_done    : out std_logic;                     -- '1' when Auto-Negotiation complete (BMSR bit 5)
        o_link_up      : out std_logic;                     -- '1' when real-time link is up (PHYSR bit 2)
        o_link_duplex  : out std_logic;                     -- '1' = Full Duplex, '0' = Half Duplex (PHYSR bit 3)
        o_link_speed   : out std_logic_vector(1 downto 0);  -- "00"=10M, "01"=100M, "10"=1000M (connect to Block 1 i_speed!)

        -- Physical MDIO / MDC Interface (connect MDIO triplet to Xilinx IOBUF)
        o_mdc          : out std_logic;
        i_mdio_i       : in  std_logic;
        o_mdio_o       : out std_logic;
        o_mdio_t       : out std_logic
    );
end entity phy_mdio_ctrl;

architecture rtl of phy_mdio_ctrl is

    -- Standard IEEE 802.3 & RTL8211F register addresses
    constant C_REG_BMSR       : std_logic_vector(4 downto 0)  := "00001"; -- 0x01
    constant C_REG_PHYID1     : std_logic_vector(4 downto 0)  := "00010"; -- 0x02
    constant C_REG_PHYID2     : std_logic_vector(4 downto 0)  := "00011"; -- 0x03
    constant C_REG_STATUS     : std_logic_vector(4 downto 0)  := std_logic_vector(to_unsigned(G_STATUS_REG_ADDR, 5));

    constant C_PHY_ADDR_VEC   : std_logic_vector(4 downto 0)  := std_logic_vector(to_unsigned(G_PHY_ADDR, 5));
    constant C_EXP_PHYID1_VEC : std_logic_vector(15 downto 0) := std_logic_vector(to_unsigned(G_EXPECTED_PHYID1, 16));

    -- Overflow-safe polling timer constants using ieee.math_real
    constant C_POLL_CYCLES    : positive := integer(ceil((real(G_CLK_FREQ_HZ) * real(G_POLL_INTERVAL_US)) / 1.0e6));
    constant C_POLL_WIDTH     : positive := integer(ceil(log2(real(C_POLL_CYCLES + 1))));
    constant C_POLL_LIMIT     : unsigned(C_POLL_WIDTH - 1 downto 0) := to_unsigned(C_POLL_CYCLES - 1, C_POLL_WIDTH);

    type t_state is (
        ST_WAIT_PHY_READY,
        ST_RD_ID1,
        ST_RD_ID2,
        ST_RD_BMSR,
        ST_RD_PHYSR,
        ST_IDLE,
        ST_USR_WAIT
    );

    signal r_state       : t_state := ST_WAIT_PHY_READY;
    signal r_poll_cnt    : unsigned(C_POLL_WIDTH - 1 downto 0) := (others => '0');

    -- Signals to/from mdio_master
    signal r_mdio_start  : std_logic := '0';
    signal r_mdio_wr_rd  : std_logic := '0';
    signal r_mdio_reg    : std_logic_vector(4 downto 0) := (others => '0');
    signal r_mdio_wdata  : std_logic_vector(15 downto 0) := (others => '0');

    signal s_mdio_rdata  : std_logic_vector(15 downto 0);
    signal s_mdio_busy   : std_logic;
    signal s_mdio_done   : std_logic;
    signal s_mdio_ack_er : std_logic;

    -- Latched PHY status registers
    signal r_phy_id1     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_phy_id2     : std_logic_vector(15 downto 0) := (others => '0');
    signal r_id1_match   : std_logic := '0';
    signal r_phy_id_ok   : std_logic := '0';
    signal r_aneg_done   : std_logic := '0';
    signal r_link_up     : std_logic := '0';
    signal r_link_duplex : std_logic := '0';
    signal r_link_speed  : std_logic_vector(1 downto 0) := "10"; -- Default 1000M

    -- User port registers
    signal r_usr_rdata   : std_logic_vector(15 downto 0) := (others => '0');
    signal r_usr_done    : std_logic := '0';
    signal r_usr_ack_err : std_logic := '0';
    signal r_usr_busy    : std_logic := '1';

    COMPONENT ila_mdio_ctrl

    PORT (
        clk : IN STD_LOGIC;

        probe0 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe1 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe2 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe3 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe4 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe5 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe6 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe7 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe8 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe9 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe10 : IN STD_LOGIC_VECTOR(0 DOWNTO 0); 
        probe11 : IN STD_LOGIC_VECTOR(1 DOWNTO 0); 
        probe12 : IN STD_LOGIC_VECTOR(4 DOWNTO 0); 
        probe13 : IN STD_LOGIC_VECTOR(15 DOWNTO 0);
        probe14 : IN STD_LOGIC_VECTOR(15 DOWNTO 0);
        probe15 : IN STD_LOGIC_VECTOR(15 DOWNTO 0);
        probe16 : IN STD_LOGIC_VECTOR(15 DOWNTO 0);
        probe17 : IN STD_LOGIC_VECTOR(15 DOWNTO 0)
    );
END COMPONENT  ;

begin

    -- Instantiate IEEE 802.3 Clause 22 MDIO Master
    u_mdio_master : entity work.mdio_master
        generic map (
            G_CLK_FREQ_HZ => G_CLK_FREQ_HZ,
            G_MDC_FREQ_HZ => G_MDC_FREQ_HZ
        )
        port map (
            i_clk      => i_clk,
            i_rst      => i_rst,
            i_start    => r_mdio_start,
            i_wr_rd_n  => r_mdio_wr_rd,
            i_phy_addr => C_PHY_ADDR_VEC,
            i_reg_addr => r_mdio_reg,
            i_wdata    => r_mdio_wdata,
            o_rdata    => s_mdio_rdata,
            o_busy     => s_mdio_busy,
            o_done     => s_mdio_done,
            o_ack_err  => s_mdio_ack_er,
            o_mdc      => o_mdc,
            i_mdio_i   => i_mdio_i,
            o_mdio_o   => o_mdio_o,
            o_mdio_t   => o_mdio_t
        );

    -- Controller & Poller FSM (clock-only sensitivity, Active-High sync reset)
    p_ctrl_fsm : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_state       <= ST_WAIT_PHY_READY;
                r_poll_cnt    <= (others => '0');
                r_mdio_start  <= '0';
                r_mdio_wr_rd  <= '0';
                r_mdio_reg    <= (others => '0');
                r_mdio_wdata  <= (others => '0');
                r_phy_id1     <= (others => '0');
                r_phy_id2     <= (others => '0');
                r_id1_match   <= '0';
                r_phy_id_ok   <= '0';
                r_aneg_done   <= '0';
                r_link_up     <= '0';
                r_link_duplex <= '0';
                r_link_speed  <= "10";
                r_usr_rdata   <= (others => '0');
                r_usr_done    <= '0';
                r_usr_ack_err <= '0';
                r_usr_busy    <= '1';
            else
                -- Default 1-cycle strobes
                r_mdio_start <= '0';
                r_usr_done   <= '0';

                case r_state is

                    when ST_WAIT_PHY_READY =>
                        r_usr_busy    <= '1';
                        r_poll_cnt    <= (others => '0');
                        r_id1_match   <= '0';
                        r_phy_id_ok   <= '0';
                        r_aneg_done   <= '0';
                        r_link_up     <= '0';
                        r_link_duplex <= '0';

                        if (i_phy_ready = '1') and (s_mdio_busy = '0') then
                            if G_POLL_ENABLE = 1 then
                                -- Start by reading PHYID1 (Reg 0x02)
                                r_mdio_wr_rd <= '0';
                                r_mdio_reg   <= C_REG_PHYID1;
                                r_mdio_start <= '1';
                                r_state      <= ST_RD_ID1;
                            else
                                r_usr_busy <= '0';
                                r_state    <= ST_IDLE;
                            end if;
                        end if;

                    when ST_RD_ID1 =>
                        r_usr_busy <= '1';

                        if s_mdio_done = '1' then
                            r_phy_id1 <= s_mdio_rdata;
                            if (s_mdio_ack_er = '0') and (s_mdio_rdata = C_EXP_PHYID1_VEC) then
                                r_id1_match <= '1';
                            else
                                r_id1_match <= '0';
                            end if;

                            -- Next: Read PHYID2 (Reg 0x03)
                            r_mdio_wr_rd <= '0';
                            r_mdio_reg   <= C_REG_PHYID2;
                            r_mdio_start <= '1';
                            r_state      <= ST_RD_ID2;
                        end if;

                    when ST_RD_ID2 =>
                        r_usr_busy <= '1';

                        if s_mdio_done = '1' then
                            r_phy_id2 <= s_mdio_rdata;
                            if (r_id1_match = '1') and (s_mdio_ack_er = '0') and
                               (s_mdio_rdata /= x"FFFF") and (s_mdio_rdata /= x"0000") then
                                r_phy_id_ok <= '1';
                            else
                                r_phy_id_ok <= '0';
                            end if;

                            -- Immediately perform first link status poll (BMSR)
                            r_mdio_wr_rd <= '0';
                            r_mdio_reg   <= C_REG_BMSR;
                            r_mdio_start <= '1';
                            r_state      <= ST_RD_BMSR;
                        end if;

                    when ST_RD_BMSR =>
                        r_usr_busy <= '1';

                        if s_mdio_done = '1' then
                            if s_mdio_ack_er = '0' then
                                r_aneg_done <= s_mdio_rdata(5); -- BMSR bit 1.5: AN Complete
                            end if;

                            -- Next: Read PHY Specific Status Register (RTL8211F Reg 0x1A)
                            r_mdio_wr_rd <= '0';
                            r_mdio_reg   <= C_REG_STATUS;
                            r_mdio_start <= '1';
                            r_state      <= ST_RD_PHYSR;
                        end if;

                    when ST_RD_PHYSR =>
                        r_usr_busy <= '1';

                        if s_mdio_done = '1' then
                            if s_mdio_ack_er = '0' then
                                r_link_up     <= s_mdio_rdata(2);          -- PHYSR 26.2: Real Time Link
                                r_link_duplex <= s_mdio_rdata(3);          -- PHYSR 26.3: 1=Full, 0=Half
                                r_link_speed  <= s_mdio_rdata(5 downto 4); -- PHYSR 26.5:4: 00=10M, 01=100M, 10=1000M
                            end if;

                            r_poll_cnt <= (others => '0');
                            r_usr_busy <= '0';
                            r_state    <= ST_IDLE;
                        end if;

                    when ST_IDLE =>
                        if i_phy_ready = '0' then
                            -- PHY re-reset detected -> clear status and wait for settle
                            r_usr_busy <= '1';
                            r_state    <= ST_WAIT_PHY_READY;

                        elsif i_usr_req = '1' then
                            -- User Read/Write request has priority over periodic polling
                            r_mdio_wr_rd <= i_usr_wr_rd_n;
                            r_mdio_reg   <= i_usr_reg_addr;
                            r_mdio_wdata <= i_usr_wdata;
                            r_mdio_start <= '1';
                            r_usr_busy   <= '1';
                            r_state      <= ST_USR_WAIT;

                        elsif (G_POLL_ENABLE = 1) and (r_poll_cnt >= C_POLL_LIMIT) then
                            r_poll_cnt <= (others => '0');
                            r_usr_busy <= '1';

                            if r_phy_id_ok = '0' then
                                -- Retry PHY ID discovery if previous attempt failed
                                r_mdio_wr_rd <= '0';
                                r_mdio_reg   <= C_REG_PHYID1;
                                r_mdio_start <= '1';
                                r_state      <= ST_RD_ID1;
                            else
                                -- Periodic status poll (BMSR -> PHYSR)
                                r_mdio_wr_rd <= '0';
                                r_mdio_reg   <= C_REG_BMSR;
                                r_mdio_start <= '1';
                                r_state      <= ST_RD_BMSR;
                            end if;

                        else
                            r_usr_busy <= '0';
                            if G_POLL_ENABLE = 1 then
                                r_poll_cnt <= r_poll_cnt + 1;
                            end if;
                        end if;

                    when ST_USR_WAIT =>
                        r_usr_busy <= '1';

                        if s_mdio_done = '1' then
                            r_usr_rdata   <= s_mdio_rdata;
                            r_usr_ack_err <= s_mdio_ack_er;
                            r_usr_done    <= '1';
                            r_usr_busy    <= '0';
                            r_state       <= ST_IDLE;
                        end if;

                end case;
            end if;
        end if;
    end process p_ctrl_fsm;

    -- Assign outputs
    o_usr_rdata   <= r_usr_rdata;
    o_usr_busy    <= r_usr_busy;
    o_usr_done    <= r_usr_done;
    o_usr_ack_err <= r_usr_ack_err;

    o_phy_id1     <= r_phy_id1;
    o_phy_id2     <= r_phy_id2;
    o_phy_id_ok   <= r_phy_id_ok;
    o_aneg_done   <= r_aneg_done;
    o_link_up     <= r_link_up;
    o_link_duplex <= r_link_duplex;
    o_link_speed  <= r_link_speed;


    ila_inst : ila_mdio_ctrl
    PORT MAP (
        clk => i_clk,



        probe0(0)   => r_usr_busy, 
        probe1(0)   => r_usr_done, 
        probe2(0)   => r_usr_ack_err, --
        probe3(0)   => i_rst, 
        probe4(0)   => s_mdio_done, 
        probe5(0)   => r_mdio_start, 
        probe6(0)   => r_mdio_wr_rd,
        probe7(0)   => r_phy_id_ok, 
        probe8(0)   => r_link_duplex, 
        probe9(0)   => r_link_up, 
        probe10(0)  => r_aneg_done, 
        probe11     => r_link_speed, 
        probe12     => r_mdio_reg, 
        probe13     => r_mdio_wdata, 
        probe14     => s_mdio_rdata,
        probe15     => r_phy_id1,
        probe16     => r_phy_id2,
        probe17     => r_usr_rdata
    );

end architecture rtl;