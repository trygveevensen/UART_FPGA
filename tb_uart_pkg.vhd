-- ============================================================================
-- uart_tb_pkg.vhd
-- Hjelpeprosedyrer for testbenker: sender og mottar UART-rammer (kun simulering).
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use work.uart_pkg.all;

package uart_tb_pkg is

  -- Sender én ramme. Kan injisere paritetsfeil, feil stoppbit og en kort
  -- støypuls (0,2 bitperioder) midt i en valgt databit.
  procedure send_frame (
    signal   line       : out std_logic;
    constant data       : in  std_logic_vector(7 downto 0);
    constant baud       : in  positive;
    constant par        : in  std_logic_vector(1 downto 0) := PAR_NONE;
    constant bad_parity : in  boolean   := false;
    constant stop_bit   : in  std_logic := '1';
    constant glitch_bit : in  integer   := -1);

  -- Mottar én ramme ved å sample midt i hver bit. baud og par leses av når
  -- startbiten er oppdaget. ok = false ved timeout, feil start/stopp/paritet.
  procedure recv_frame (
    signal   line    : in  std_logic;
    signal   baud    : in  baud_t;
    signal   par     : in  std_logic_vector(1 downto 0);
    variable data    : out std_logic_vector(7 downto 0);
    variable ok      : out boolean;
    constant timeout : in  time := 1 sec);

end package uart_tb_pkg;

package body uart_tb_pkg is

  procedure send_frame (
    signal   line       : out std_logic;
    constant data       : in  std_logic_vector(7 downto 0);
    constant baud       : in  positive;
    constant par        : in  std_logic_vector(1 downto 0) := PAR_NONE;
    constant bad_parity : in  boolean   := false;
    constant stop_bit   : in  std_logic := '1';
    constant glitch_bit : in  integer   := -1) is
    variable bit_t : time := 1 sec / baud;
    variable p     : std_logic;
  begin
    line <= '0';                                   -- startbit
    wait for bit_t;
    for i in 0 to 7 loop                           -- databit, LSB først
      line <= data(i);
      if i = glitch_bit then
        wait for bit_t * 0.4;
        line <= not data(i);
        wait for bit_t * 0.2;
        line <= data(i);
        wait for bit_t * 0.4;
      else
        wait for bit_t;
      end if;
    end loop;
    if parity_enabled(par) then
      p := parity_bit(data, par);
      if bad_parity then
        p := not p;
      end if;
      line <= p;
      wait for bit_t;
    end if;
    line <= stop_bit;
    wait for bit_t;
    line <= '1';
  end procedure send_frame;

  procedure recv_frame (
    signal   line    : in  std_logic;
    signal   baud    : in  baud_t;
    signal   par     : in  std_logic_vector(1 downto 0);
    variable data    : out std_logic_vector(7 downto 0);
    variable ok      : out boolean;
    constant timeout : in  time := 1 sec) is
    variable bit_t : time;
    variable d     : std_logic_vector(7 downto 0) := (others => '0');
  begin
    ok   := false;
    data := (others => '0');
    wait until line = '0' for timeout;
    if line /= '0' then
      return;                                      -- timeout
    end if;
    bit_t := 1 sec / baud;
    wait for bit_t / 2;                            -- midt i startbiten
    if line /= '0' then
      return;
    end if;
    for i in 0 to 7 loop
      wait for bit_t;
      d(i) := line;
    end loop;
    ok := true;
    if parity_enabled(par) then
      wait for bit_t;
      if line /= parity_bit(d, par) then
        ok := false;
      end if;
    end if;
    wait for bit_t;                                -- midt i stoppbiten
    if line /= '1' then
      ok := false;
    end if;
    data := d;
  end procedure recv_frame;

end package body uart_tb_pkg;
