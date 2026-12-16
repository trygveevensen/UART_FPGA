-- ============================================================================
-- tb_uart_tx.vhd
-- Selvkontrollerende testbenk for uart_tx.
-- Sjekker rammeformat, paritet, tx_busy og endring av baud-rate/paritet
-- under kjøring.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use work.uart_pkg.all;
use work.uart_tb_pkg.all;

entity tb_uart_tx is
end entity tb_uart_tx;

architecture sim of tb_uart_tx is

  constant CLK_PERIOD : time := 20 ns;

  type int_arr is array (natural range <>) of integer;
  constant BAUDS : int_arr := (9600, 115_200, 100_000, 400_000, 1_000_000);

  type par_arr is array (0 to 2) of std_logic_vector(1 downto 0);
  constant PARS : par_arr := (PAR_NONE, PAR_EVEN, PAR_ODD);

  signal clk      : std_logic := '0';
  signal reset    : std_logic := '1';
  signal baud     : baud_t := 9600;
  signal par      : std_logic_vector(1 downto 0) := PAR_NONE;
  signal tx_data  : std_logic_vector(7 downto 0) := (others => '0');
  signal tx_start : std_logic := '0';
  signal tx_busy  : std_logic;
  signal tx       : std_logic;

  signal done : boolean := false;

begin

  p_clk : process
  begin
    while not done loop
      clk <= '0';
      wait for CLK_PERIOD / 2;
      clk <= '1';
      wait for CLK_PERIOD / 2;
    end loop;
    wait;
  end process p_clk;

  dut : entity work.uart_tx
    generic map (CLK_FREQ => 50_000_000)
    port map (
      clk => clk, reset => reset,
      baud_rate => baud, parity_mode => par,
      tx_data => tx_data, tx_start => tx_start,
      tx_busy => tx_busy, tx => tx);

  p_stim : process
    variable d  : std_logic_vector(7 downto 0);
    variable ok : boolean;

    procedure send_and_check (constant b : in std_logic_vector(7 downto 0)) is
    begin
      assert tx = '1' and tx_busy = '0'
        report "TX ikke idle før sending" severity error;
      tx_data  <= b;
      tx_start <= '1';
      wait until rising_edge(clk);
      tx_start <= '0';
      recv_frame(tx, baud, par, d, ok, 5 ms);
      assert ok
        report "Ugyldig ramme fra TX (start/paritet/stopp)" severity error;
      assert d = b
        report "Feil data fra TX" severity error;
      assert tx_busy = '1'
        report "tx_busy ikke høy under stoppbit" severity error;
      wait for 1 sec / baud;
      wait for 4 * CLK_PERIOD;
      assert tx_busy = '0'
        report "tx_busy ikke lav etter ramme" severity error;
    end procedure send_and_check;

  begin
    reset <= '1';
    wait for 10 * CLK_PERIOD;
    reset <= '0';
    wait for 10 * CLK_PERIOD;

    for b in BAUDS'range loop
      for p in PARS'range loop
        baud <= BAUDS(b);
        par  <= PARS(p);
        wait for 4 * CLK_PERIOD;                     -- TX i IDLE overtar konfig
        report "Konfig: " & integer'image(BAUDS(b)) & " bit/s, paritet "
               & std_logic'image(PARS(p)(1)) & std_logic'image(PARS(p)(0));
        send_and_check(x"55");
        send_and_check(x"A3");
        send_and_check(x"00");
        send_and_check(x"FF");
      end loop;
    end loop;

    wait for 100 * CLK_PERIOD;
    report "tb_uart_tx ferdig" severity note;
    done <= true;
    wait;
  end process p_stim;

end architecture sim;
