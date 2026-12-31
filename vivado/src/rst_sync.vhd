--------------------------------------------------------------------------------
-- Module Name : rst_sync
-- Description : Purely Synchronous Reset Synchronizer (Xilinx UG949/UG901).
--               Process sensitivity list contains ONLY clock (i_clk).
--               Input reset feeds only stage 0 and propagates through all
--               G_STAGES flip-flops to eliminate metastability on both
--               assertion and de-assertion (equivalent to xpm_cdc_sync_rst).
--
--               VHDL-93 & Vivado Block Design compatible.
--               Polarity generics: 0 = Active-Low, 1 = Active-High.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity rst_sync is
    generic (
        G_STAGES         : integer range 2 to 16 := 3; -- Number of sync FF stages (>= 2)
        G_IN_RST_ACTIVE  : integer range 0 to 1  := 1; -- Input polarity:  0 = Active-Low, 1 = Active-High
        G_OUT_RST_ACTIVE : integer range 0 to 1  := 1  -- Output polarity: 0 = Active-Low, 1 = Active-High (Xilinx FDRE/FDSE native)
    );
    port (
        i_clk    : in  std_logic; -- Target clock domain
        i_rst_in : in  std_logic; -- External or cross-domain reset input
        o_rst    : out std_logic  -- Synchronized reset output in i_clk domain
    );
end entity rst_sync;

architecture rtl of rst_sync is

    constant C_IN_ACT_VEC   : unsigned(0 downto 0) := to_unsigned(G_IN_RST_ACTIVE, 1);
    constant C_OUT_ACT_VEC  : unsigned(0 downto 0) := to_unsigned(G_OUT_RST_ACTIVE, 1);
    constant C_IN_ASSERT    : std_logic := C_IN_ACT_VEC(0);
    constant C_OUT_ASSERT   : std_logic := C_OUT_ACT_VEC(0);
    constant C_OUT_DEASSERT : std_logic := not C_OUT_ASSERT;

    -- Initialized to asserted state for safe Xilinx GSR power-on behavior
    signal r_sync : std_logic_vector(G_STAGES - 1 downto 0) := (others => C_OUT_ASSERT);

    -- Xilinx UG901 / UG949 synthesis attributes for CDC synchronizers
    attribute ASYNC_REG     : string;
    attribute SHREG_EXTRACT : string;
    attribute ASYNC_REG     of r_sync : signal is "TRUE";
    attribute SHREG_EXTRACT of r_sync : signal is "NO";

begin

    -- Purely synchronous shift-chain synchronizer (clock-only sensitivity list)
    p_sync : process(i_clk)
    begin
        if rising_edge(i_clk) then
            if i_rst_in = C_IN_ASSERT then
                r_sync <= r_sync(G_STAGES - 2 downto 0) & C_OUT_ASSERT;
            else
                r_sync <= r_sync(G_STAGES - 2 downto 0) & C_OUT_DEASSERT;
            end if;
        end if;
    end process p_sync;

    o_rst <= r_sync(G_STAGES - 1);

end architecture rtl;