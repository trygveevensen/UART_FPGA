-- ============================================================================
-- uart_pkg.vhd
-- Felles typer, konstanter og hjelpefunksjoner for UART-modulene.
-- Må kompileres først.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;

package uart_pkg is

  -- Baud-rate i bit/s (heltall). Øvre grense dekker 1 Mbit/s med god margin.
  subtype baud_t is integer range 0 to 4_000_000;

  -- Antall punktprøver per bitperiode i RX
  constant OVERSAMPLE : positive := 8;

  -- Paritetsmodus (parity_mode-signalet)
  constant PAR_NONE : std_logic_vector(1 downto 0) := "00";
  constant PAR_EVEN : std_logic_vector(1 downto 0) := "01";
  constant PAR_ODD  : std_logic_vector(1 downto 0) := "10";

  -- True for like og odde paritet ("11" behandles som ingen paritet)
  function parity_enabled (mode : std_logic_vector(1 downto 0)) return boolean;

  -- Paritetsbiten som skal sendes/forventes for gitt data og modus
  function parity_bit (data : std_logic_vector(7 downto 0);
                       mode : std_logic_vector(1 downto 0)) return std_logic;

end package uart_pkg;

package body uart_pkg is

  function parity_enabled (mode : std_logic_vector(1 downto 0)) return boolean is
  begin
    return mode = PAR_EVEN or mode = PAR_ODD;
  end function parity_enabled;

  function parity_bit (data : std_logic_vector(7 downto 0);
                       mode : std_logic_vector(1 downto 0)) return std_logic is
    variable p : std_logic := '0';
  begin
    for i in data'range loop
      p := p xor data(i);
    end loop;
    if mode = PAR_ODD then
      p := not p;
    end if;
    return p;
  end function parity_bit;

end package body uart_pkg;
