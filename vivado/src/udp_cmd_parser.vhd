--------------------------------------------------------------------------------
-- Module Name : udp_cmd_parser
-- Description : Parses framed 5-byte Little-Endian UDP control packets from PC GUI:
--                 Byte 0 : Start header = 0xAA
--                 Byte 1 : Command      = 0xAB (Start) or 0xCD (Stop)
--                 Byte 2 : Freq Step LSB (int16 Little-Endian)
--                 Byte 3 : Freq Step MSB (int16 Little-Endian)
--                 Byte 4 : End footer   = 0xBB (with tlast = '1')
--
--               Rejects any packet that is not strictly 5 bytes or fails header,
--               command, or footer validation. On valid command, latches run
--               enable, signed 16-bit frequency step, and sender MAC/IP/Port.
--
--               Xilinx UG949/UG901 compliant:
--                 - Clock-only sensitivity list, Active-High synchronous reset
--                 - ZERO variables, ZERO custom functions, ZERO booleans
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity udp_cmd_parser is
    port (
        i_clk         : in  std_logic;
        i_rst         : in  std_logic; -- Active-High synchronous reset

        -- Input Pure UDP Payload Stream from rtl8211f_udp_core
        s_udp_tdata   : in  std_logic_vector(7 downto 0);
        s_udp_tvalid  : in  std_logic;
        s_udp_tlast   : in  std_logic;

        -- Sender Metadata from rtl8211f_udp_core (stable throughout payload)
        i_rx_src_mac  : in  std_logic_vector(47 downto 0);
        i_rx_src_ip   : in  std_logic_vector(31 downto 0);
        i_rx_src_port : in  std_logic_vector(15 downto 0);

        -- Latched Control Outputs
        o_run_en      : out std_logic;                     -- '1'=Start (0xAB), '0'=Stop (0xCD)
        o_freq_step   : out signed(15 downto 0);           -- Signed 16-bit frequency step
        o_dst_mac     : out std_logic_vector(47 downto 0); -- Latched PC MAC
        o_dst_ip      : out std_logic_vector(31 downto 0); -- Latched PC IP
        o_dst_port    : out std_logic_vector(15 downto 0); -- Latched PC UDP Port
        o_dst_valid   : out std_logic;                     -- '1' once at least one valid cmd arrived

        -- 1-Cycle Diagnostic Pulses
        o_cmd_valid   : out std_logic;                     -- Pulsed on valid 5-byte command
        o_cmd_err     : out std_logic                      -- Pulsed on malformed/wrong-len packet
    );
end entity udp_cmd_parser;

architecture rtl of udp_cmd_parser is

    constant C_HDR_BYTE : std_logic_vector(7 downto 0) := x"AA";
    constant C_CMD_START: std_logic_vector(7 downto 0) := x"AB";
    constant C_CMD_STOP : std_logic_vector(7 downto 0) := x"CD";
    constant C_FTR_BYTE : std_logic_vector(7 downto 0) := x"BB";

    signal r_idx        : unsigned(2 downto 0) := (others => '0');
    signal r_hdr_ok     : std_logic := '0';
    signal r_cmd_ok     : std_logic := '0';
    signal r_cmd_byte   : std_logic_vector(7 downto 0) := (others => '0');
    signal r_step_lsb   : std_logic_vector(7 downto 0) := (others => '0');
    signal r_step_msb   : std_logic_vector(7 downto 0) := (others => '0');

    signal r_run_en     : std_logic := '0';
    signal r_freq_step  : signed(15 downto 0) := (others => '0');
    signal r_dst_mac    : std_logic_vector(47 downto 0) := (others => '0');
    signal r_dst_ip     : std_logic_vector(31 downto 0) := (others => '0');
    signal r_dst_port   : std_logic_vector(15 downto 0) := (others => '0');
    signal r_dst_valid  : std_logic := '0';
    signal r_cmd_valid  : std_logic := '0';
    signal r_cmd_err    : std_logic := '0';

begin

    p_cmd_parse : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst = '1' then
                r_idx       <= (others => '0');
                r_hdr_ok    <= '0';
                r_cmd_ok    <= '0';
                r_cmd_byte  <= (others => '0');
                r_step_lsb  <= (others => '0');
                r_step_msb  <= (others => '0');
                r_run_en    <= '0';
                r_freq_step <= (others => '0');
                r_dst_mac   <= (others => '0');
                r_dst_ip    <= (others => '0');
                r_dst_port  <= (others => '0');
                r_dst_valid <= '0';
                r_cmd_valid <= '0';
                r_cmd_err   <= '0';
            else
                -- Default 1-cycle diagnostic strobes
                r_cmd_valid <= '0';
                r_cmd_err   <= '0';

                if s_udp_tvalid = '1' then
                    case to_integer(r_idx) is
                        when 0 =>
                            if s_udp_tdata = C_HDR_BYTE then
                                r_hdr_ok <= '1';
                            else
                                r_hdr_ok <= '0';
                            end if;
                            if s_udp_tlast = '1' then
                                r_cmd_err <= '1';
                            end if;

                        when 1 =>
                            r_cmd_byte <= s_udp_tdata;
                            if (s_udp_tdata = C_CMD_START) or (s_udp_tdata = C_CMD_STOP) then
                                r_cmd_ok <= '1';
                            else
                                r_cmd_ok <= '0';
                            end if;
                            if s_udp_tlast = '1' then
                                r_cmd_err <= '1';
                            end if;

                        when 2 =>
                            r_step_lsb <= s_udp_tdata;
                            if s_udp_tlast = '1' then
                                r_cmd_err <= '1';
                            end if;

                        when 3 =>
                            r_step_msb <= s_udp_tdata;
                            if s_udp_tlast = '1' then
                                r_cmd_err <= '1';
                            end if;

                        when 4 =>
                            if (s_udp_tlast = '1') and (s_udp_tdata = C_FTR_BYTE) and
                               (r_hdr_ok = '1') and (r_cmd_ok = '1') then
                                -- Valid 5-byte framed command!
                                if r_cmd_byte = C_CMD_START then
                                    r_run_en <= '1';
                                else
                                    r_run_en <= '0';
                                end if;
                                r_freq_step <= signed(r_step_msb & r_step_lsb);
                                r_dst_mac   <= i_rx_src_mac;
                                r_dst_ip    <= i_rx_src_ip;
                                r_dst_port  <= i_rx_src_port;
                                r_dst_valid <= '1';
                                r_cmd_valid <= '1';
                            elsif s_udp_tlast = '1' then
                                -- Wrong header, command, or footer on byte 4
                                r_cmd_err <= '1';
                            end if;

                        when others =>
                            -- Packet longer than 5 bytes: drain until tlast
                            if s_udp_tlast = '1' then
                                r_cmd_err <= '1';
                            end if;
                    end case;

                    -- Reset byte index at end of UDP packet, else advance (saturate at 5)
                    if s_udp_tlast = '1' then
                        r_idx    <= (others => '0');
                        r_hdr_ok <= '0';
                        r_cmd_ok <= '0';
                    elsif r_idx < to_unsigned(5, 3) then
                        r_idx <= r_idx + 1;
                    end if;
                end if;
            end if;
        end if;
    end process p_cmd_parse;

    o_run_en    <= r_run_en;
    o_freq_step <= r_freq_step;
    o_dst_mac   <= r_dst_mac;
    o_dst_ip    <= r_dst_ip;
    o_dst_port  <= r_dst_port;
    o_dst_valid <= r_dst_valid;
    o_cmd_valid <= r_cmd_valid;
    o_cmd_err   <= r_cmd_err;

end architecture rtl;
