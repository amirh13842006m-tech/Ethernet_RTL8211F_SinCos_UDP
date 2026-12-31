--------------------------------------------------------------------------------
-- Module Name : eth_crc32
-- Description : High-speed parallel 8-bit IEEE 802.3 Ethernet CRC-32 engine.
--               Polynomial (reflected, LSB-first): 0xEDB88320 (normal 0x04C11DB7)
--               Initial value : 0xFFFFFFFF
--               Final XOR     : 0xFFFFFFFF (o_crc = not r_crc)
--
--               TX usage: Feed frame bytes (Dest MAC .. last Payload/Pad byte).
--                         Transmit FCS wire bytes: o_crc(7:0), (15:8), (23:16), (31:24).
--               RX usage: Feed all frame bytes INCLUDING the 4 wire FCS bytes.
--                         Valid frame iff r_crc = 0xDEBB20E3 (o_crc_ok = '1').
--
--               Xilinx UG949/UG901 compliant: clock-only sensitivity, Active-High
--               sync reset, zero custom functions, zero booleans.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

entity eth_crc32 is
    port (
        i_clk    : in  std_logic;
        i_rst    : in  std_logic;                     -- Active-High synchronous reset
        i_init   : in  std_logic;                     -- Synchronous initialize to 0xFFFFFFFF
        i_en     : in  std_logic;                     -- Process i_data on rising edge when '1'
        i_data   : in  std_logic_vector(7 downto 0);  -- Input byte (LSB-first per IEEE 802.3)
        o_crc    : out std_logic_vector(31 downto 0); -- Complemented FCS (send [7:0] first on wire)
        o_crc_ok : out std_logic                      -- '1' when raw register equals IEEE residue 0xDEBB20E3
    );
end entity eth_crc32;

architecture rtl of eth_crc32 is

    constant C_POLY_REFLECTED : std_logic_vector(31 downto 0) := x"EDB88320";
    constant C_CRC_RESIDUE    : std_logic_vector(31 downto 0) := x"DEBB20E3";

    signal r_crc : std_logic_vector(31 downto 0) := (others => '1');

begin

    -- Static 8-bit loop unrolls in Vivado into minimal ~60-LUT parallel XOR tree
    p_crc32 : process(i_clk)
        variable v_crc : std_logic_vector(31 downto 0);
        variable v_fb  : std_logic;
    begin
        if rising_edge(i_clk) then
            if (i_rst = '1') or (i_init = '1') then
                r_crc <= (others => '1');
            elsif i_en = '1' then
                v_crc := r_crc;
                for i in 0 to 7 loop
                    v_fb  := v_crc(0) xor i_data(i);
                    v_crc := '0' & v_crc(31 downto 1);
                    if v_fb = '1' then
                        v_crc := v_crc xor C_POLY_REFLECTED;
                    end if;
                end loop;
                r_crc <= v_crc;
            end if;
        end if;
    end process p_crc32;

    o_crc    <= not r_crc;
    o_crc_ok <= '1' when r_crc = C_CRC_RESIDUE else '0';

end architecture rtl;