-- ============================================================================
-- tb_uart_system.vhd
-- Systemtest av RX + TX + CTRL (uten toppnivåets pinner).
-- Testbenken oppfører seg som mikrokontrolleren (ESP32): den sender rammer
-- inn på rx_line og tar imot det FPGA-en sender på tx_line.
--
--   T1  loopback, 7-segment og LED            REQ_CTRL_01/02/03
--   T2  knappetrykk sender ett tegn           REQ_CTRL_04
--   T3  knappetrykk sender streng             REQ_CTRL_05
--   T4  baud-rate og paritet fra brytere      REQ_CTRL_06, RX_09, TX_06
--   T5  paritetsfeil forkastes                REQ_RX_08
--   T6  tett påfølgende tegn, loopback uten tap
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.uart_pkg.all;
use work.uart_tb_pkg.all;

entity tb_uart_system is
end entity tb_uart_system;

architecture sim of tb_uart_system is

  constant CLK_PERIOD : time := 20 ns;
  constant MSG        : string := "HELLO FPGA!" & CR & LF;

  signal clk   : std_logic := '0';
  signal reset : std_logic := '1';

  signal rx_line : std_logic := '1';   -- fra "mikrokontroller" til FPGA
  signal tx_line : std_logic;          -- fra FPGA til "mikrokontroller"

  signal sw  : std_logic_vector(9 downto 0) := (others => '0');
  signal btn : std_logic := '1';       -- KEY1, aktiv lav

  signal baud : baud_t;
  signal par  : std_logic_vector(1 downto 0);

  signal rx_data       : std_logic_vector(7 downto 0);
  signal rx_valid      : std_logic;
  signal rx_frame_err  : std_logic;
  signal rx_parity_err : std_logic;
  signal tx_data       : std_logic_vector(7 downto 0);
  signal tx_start      : std_logic;
  signal tx_busy       : std_logic;

  signal hex_hi, hex_lo, hex_baud : std_logic_vector(7 downto 0);
  signal led_rx, led_ferr, led_perr : std_logic;

  -- Logg over alt FPGA-en sender
  type byte_arr is array (0 to 127) of std_logic_vector(7 downto 0);
  signal rx_log : byte_arr := (others => (others => '0'));
  signal log_n  : natural := 0;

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

  u_rx : entity work.uart_rx
    generic map (CLK_FREQ => 50_000_000, MAJORITY => true)
    port map (
      clk => clk, reset => reset, rx => rx_line,
      baud_rate => baud, parity_mode => par,
      rx_data => rx_data, rx_valid => rx_valid,
      rx_frame_err => rx_frame_err, rx_parity_err => rx_parity_err);

  u_tx : entity work.uart_tx
    generic map (CLK_FREQ => 50_000_000)
    port map (
      clk => clk, reset => reset,
      baud_rate => baud, parity_mode => par,
      tx_data => tx_data, tx_start => tx_start,
      tx_busy => tx_busy, tx => tx_line);

  u_ctrl : entity work.ctrl
    generic map (CLK_FREQ => 50_000_000, LED_TIME_MS => 1, DEBOUNCE_MS => 1)
    port map (
      clk => clk, reset => reset,
      rx_data => rx_data, rx_valid => rx_valid,
      rx_frame_err => rx_frame_err, rx_parity_err => rx_parity_err,
      tx_data => tx_data, tx_start => tx_start, tx_busy => tx_busy,
      btn_send => btn, sw => sw,
      baud_rate => baud, parity_mode => par,
      hex_hi => hex_hi, hex_lo => hex_lo, hex_baud => hex_baud,
      led_rx => led_rx, led_frame_err => led_ferr, led_parity_err => led_perr);

  -- --------------------------------------------------------------------------
  -- Mottaker som logger alle gyldige rammer fra FPGA (bruker gjeldende baud/par)
  -- --------------------------------------------------------------------------
  p_collect : process
    variable d  : std_logic_vector(7 downto 0);
    variable ok : boolean;
    variable n  : natural := 0;
  begin
    while not done loop
      recv_frame(tx_line, baud, par, d, ok, 10 ms);
      if ok then
        rx_log(n) <= d;
        n         := n + 1;
        log_n     <= n;
      end if;
    end loop;
    wait;
  end process p_collect;

  -- --------------------------------------------------------------------------
  -- Stimuli
  -- --------------------------------------------------------------------------
  p_stim : process
    variable mark : natural;

    procedure wait_log (constant n : in natural; constant t : in time) is
    begin
      if log_n < n then
        wait until log_n >= n for t;
      end if;
      assert log_n >= n
        report "Mottok for få byte fra FPGA: " & integer'image(log_n)
               & " < " & integer'image(n) severity error;
    end procedure wait_log;

    procedure expect_byte (constant idx : in natural;
                           constant exp : in std_logic_vector(7 downto 0)) is
    begin
      assert rx_log(idx) = exp
        report "Feil byte: fikk "
               & integer'image(to_integer(unsigned(rx_log(idx))))
               & ", forventet "
               & integer'image(to_integer(unsigned(exp))) severity error;
    end procedure expect_byte;

    procedure set_sw (constant baud_sel : in std_logic_vector(3 downto 0);
                      constant par_sel  : in std_logic_vector(1 downto 0);
                      constant str_sel  : in std_logic) is
    begin
      sw(3 downto 0) <= baud_sel;
      sw(5 downto 4) <= par_sel;
      sw(6)          <= str_sel;
      wait for 10 * CLK_PERIOD;
    end procedure set_sw;

    procedure press_button is
    begin
      btn <= '0';
      wait for 3 ms;
      btn <= '1';
      wait for 3 ms;
    end procedure press_button;

  begin
    reset <= '1';
    wait for 10 * CLK_PERIOD;
    reset <= '0';
    wait for 10 * CLK_PERIOD;

    ------------------------------------------------------------------------
    report "T1: loopback, 9600 bit/s, ingen paritet";
    set_sw("0000", "00", '0');
    assert baud = 9600 and par = PAR_NONE report "T1: feil konfig" severity error;
    mark := log_n;
    send_frame(rx_line, x"41", baud);
    assert led_rx = '1' report "T1: LED tent ikke" severity error;
    assert hex_hi = "10011001" and hex_lo = "11111001"
      report "T1: 7-segment viser ikke 0x41" severity error;
    wait_log(mark + 1, 5 ms);
    expect_byte(mark, x"41");
    wait for 2 ms;
    assert led_rx = '0' report "T1: LED slukket ikke" severity error;

    ------------------------------------------------------------------------
    report "T2: knappetrykk sender ett tegn";
    mark := log_n;
    press_button;
    wait_log(mark + 1, 5 ms);
    expect_byte(mark, x"41");

    ------------------------------------------------------------------------
    report "T3: knappetrykk sender streng";
    set_sw("0000", "00", '1');
    mark := log_n;
    press_button;
    wait_log(mark + MSG'length, 30 ms);
    for i in 0 to MSG'length - 1 loop
      expect_byte(mark + i,
                  std_logic_vector(to_unsigned(character'pos(MSG(MSG'low + i)), 8)));
    end loop;
    set_sw("0000", "00", '0');

    ------------------------------------------------------------------------
    report "T4a: 1 Mbit/s, ingen paritet";
    set_sw("1010", "00", '0');
    assert baud = 1_000_000 report "T4a: feil baud" severity error;
    assert hex_baud = "10001000" report "T4a: baud-indeks feil på HEX2" severity error;
    mark := log_n;
    send_frame(rx_line, x"5A", baud);
    wait_log(mark + 1, 1 ms);
    expect_byte(mark, x"5A");
    wait for 20 us;

    report "T4b: 300 kbit/s, like paritet";
    set_sw("0011", "01", '0');
    assert baud = 300_000 and par = PAR_EVEN report "T4b: feil konfig" severity error;
    mark := log_n;
    send_frame(rx_line, x"C3", baud, par);
    wait_log(mark + 1, 1 ms);
    expect_byte(mark, x"C3");
    wait for 20 us;

    report "T4c: 100 kbit/s, odde paritet";
    set_sw("0001", "10", '0');
    assert baud = 100_000 and par = PAR_ODD report "T4c: feil konfig" severity error;
    mark := log_n;
    send_frame(rx_line, x"96", baud, par);
    wait_log(mark + 1, 1 ms);
    expect_byte(mark, x"96");
    wait for 20 us;

    ------------------------------------------------------------------------
    report "T5: paritetsfeil forkastes";
    mark := log_n;
    send_frame(rx_line, x"77", baud, par, true);
    assert led_perr = '1' report "T5: paritetsfeil-LED tent ikke" severity error;
    wait for 500 us;
    assert log_n = mark report "T5: tegn ekkoet til tross for paritetsfeil" severity error;
    send_frame(rx_line, x"78", baud, par);
    wait_log(mark + 1, 1 ms);
    expect_byte(mark, x"78");

    ------------------------------------------------------------------------
    report "T6: tett påfølgende tegn, 1 Mbit/s";
    set_sw("1010", "00", '0');
    mark := log_n;
    send_frame(rx_line, x"11", baud);
    send_frame(rx_line, x"22", baud);
    send_frame(rx_line, x"33", baud);
    send_frame(rx_line, x"44", baud);
    wait_log(mark + 4, 1 ms);
    expect_byte(mark,     x"11");
    expect_byte(mark + 1, x"22");
    expect_byte(mark + 2, x"33");
    expect_byte(mark + 3, x"44");

    wait for 200 us;
    report "tb_uart_system ferdig" severity note;
    done <= true;
    wait;
  end process p_stim;

end architecture sim;
