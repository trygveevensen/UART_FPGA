-- ============================================================================
-- tb_ctrl.vhd
-- Selvkontrollerende testbenk for ctrl (enhetstest, uten RX og TX).
-- RX-signalene drives direkte fra testbenken, og TX er erstattet av en enkel
-- modell som logger alle byte CTRL ber den sende, og er opptatt i
-- TX_BUSY_CYCLES klokkeperioder per byte.
--
--   T0   tilstand etter reset
--   T1   7-segment og LED ved mottak            REQ_CTRL_01, REQ_CTRL_02
--   T2   loopback, umiddelbar sending           REQ_CTRL_03
--   T3   visningen endres kun ved rx_valid
--   T4   knappetrykk sender tegn                REQ_CTRL_04
--   T5   knappetrykk sender streng              REQ_CTRL_05
--   T6   sendekoe: tett rekke av tegn
--   T7   full sendekoe forkaster nye tegn
--   T8   kort knappeprell ignoreres (debounce)
--   T9   baud-rate og paritet fra brytere       REQ_CTRL_06
--   T10  feil-LED-er (framing og paritet)
--   T11  reset tommer sendekoen
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.uart_pkg.all;

entity tb_ctrl is
end entity tb_ctrl;

architecture sim of tb_ctrl is

  constant CLK_PERIOD     : time     := 20 ns;                 -- 50 MHz
  constant TX_BUSY_CYCLES : positive := 200;                   -- TX-modell: 4 us per byte
  constant MSG            : string   := "HELLO FPGA!" & CR & LF;

  -- 7-segment-monster (aktiv lav, bit 7 = punktum) for 0..F
  type seg_arr is array (0 to 15) of std_logic_vector(7 downto 0);
  constant SEG : seg_arr := (
    "11000000", "11111001", "10100100", "10110000",
    "10011001", "10010010", "10000010", "11111000",
    "10000000", "10010000", "10001000", "10000011",
    "11000110", "10100001", "10000110", "10001110");

  signal clk            : std_logic := '0';
  signal reset          : std_logic := '1';

  signal rx_data        : std_logic_vector(7 downto 0) := (others => '0');
  signal rx_valid       : std_logic := '0';
  signal rx_frame_err   : std_logic := '0';
  signal rx_parity_err  : std_logic := '0';

  signal tx_data        : std_logic_vector(7 downto 0);
  signal tx_start       : std_logic;
  signal tx_busy        : std_logic := '0';

  signal btn_send       : std_logic := '1';                    -- KEY1, aktiv lav
  signal sw             : std_logic_vector(9 downto 0) := (others => '0');

  signal baud_rate      : baud_t;
  signal parity_mode    : std_logic_vector(1 downto 0);

  signal hex_hi         : std_logic_vector(7 downto 0);
  signal hex_lo         : std_logic_vector(7 downto 0);
  signal hex_baud       : std_logic_vector(7 downto 0);
  signal led_rx         : std_logic;
  signal led_frame_err  : std_logic;
  signal led_parity_err : std_logic;

  -- Logg over alle byte CTRL har bedt TX-modellen sende
  type byte_arr is array (0 to 127) of std_logic_vector(7 downto 0);
  signal tx_log : byte_arr := (others => (others => '0'));
  signal tx_cnt : natural := 0;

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

  dut : entity work.ctrl
    generic map (CLK_FREQ => 50_000_000, LED_TIME_MS => 1, DEBOUNCE_MS => 1)
    port map (
      clk            => clk,
      reset          => reset,
      rx_data        => rx_data,
      rx_valid       => rx_valid,
      rx_frame_err   => rx_frame_err,
      rx_parity_err  => rx_parity_err,
      tx_data        => tx_data,
      tx_start       => tx_start,
      tx_busy        => tx_busy,
      btn_send       => btn_send,
      sw             => sw,
      baud_rate      => baud_rate,
      parity_mode    => parity_mode,
      hex_hi         => hex_hi,
      hex_lo         => hex_lo,
      hex_baud       => hex_baud,
      led_rx         => led_rx,
      led_frame_err  => led_frame_err,
      led_parity_err => led_parity_err);

  -- --------------------------------------------------------------------------
  -- TX-modell: logger byte ved tx_start og er opptatt i TX_BUSY_CYCLES
  -- --------------------------------------------------------------------------
  p_tx_model : process (clk)
    variable busy_cnt : natural := 0;
  begin
    if rising_edge(clk) then
      if reset = '1' then
        busy_cnt := 0;
        tx_busy  <= '0';
      elsif tx_start = '1' then
        tx_log(tx_cnt) <= tx_data;
        tx_cnt         <= tx_cnt + 1;
        busy_cnt       := TX_BUSY_CYCLES;
        tx_busy        <= '1';
      elsif busy_cnt > 0 then
        busy_cnt := busy_cnt - 1;
        if busy_cnt = 0 then
          tx_busy <= '0';
        end if;
      end if;
    end if;
  end process p_tx_model;

  -- --------------------------------------------------------------------------
  -- Stimuli og kontroll
  -- --------------------------------------------------------------------------
  p_stim : process

    variable errors   : natural := 0;
    variable mark     : natural := 0;
    variable exp_baud : integer := 0;

    procedure check (constant cond : in boolean;
                     constant txt  : in string) is
    begin
      if not cond then
        errors := errors + 1;
        report "FEIL: " & txt severity error;
      end if;
    end procedure check;

    -- Venter til CTRL har bedt om minst n byte totalt
    procedure wait_tx (constant n    : in natural;
                       constant t    : in time;
                       constant name : in string) is
    begin
      if tx_cnt < n then
        wait until tx_cnt >= n for t;
      end if;
      check(tx_cnt >= n, name & ": for faa byte sendt");
    end procedure wait_tx;

    procedure expect_tx (constant idx  : in natural;
                         constant exp  : in std_logic_vector(7 downto 0);
                         constant name : in string) is
    begin
      check(tx_log(idx) = exp, name & ": feil byte sendt");
    end procedure expect_tx;

    -- rx_valid-puls pa en klokkeperiode
    procedure pulse_rx (constant b : in std_logic_vector(7 downto 0)) is
    begin
      rx_data  <= b;
      rx_valid <= '1';
      wait until rising_edge(clk);
      rx_valid <= '0';
    end procedure pulse_rx;

    procedure press_button is
    begin
      btn_send <= '0';
      wait for 2 ms;
      btn_send <= '1';
      wait for 2 ms;
    end procedure press_button;

    procedure loopback_check (constant b    : in std_logic_vector(7 downto 0);
                              constant name : in string) is
      variable m : natural;
    begin
      m := tx_cnt;
      pulse_rx(b);
      wait_tx(m + 1, 1 ms, name);
      expect_tx(m, b, name);
    end procedure loopback_check;

    procedure check_par (constant sel : in std_logic_vector(1 downto 0);
                         constant exp : in std_logic_vector(1 downto 0);
                         constant name : in string) is
    begin
      sw(5 downto 4) <= sel;
      wait for 10 * CLK_PERIOD;
      check(parity_mode = exp, name);
    end procedure check_par;

  begin
    reset <= '1';
    wait for 10 * CLK_PERIOD;
    reset <= '0';
    wait for 10 * CLK_PERIOD;

    ------------------------------------------------------------------------
    report "T0: tilstand etter reset";
    check(hex_hi = SEG(0) and hex_lo = SEG(0), "T0: 7-segment skal vise 00");
    check(led_rx = '0' and led_frame_err = '0' and led_parity_err = '0',
          "T0: LED-er skal vaere slukket");
    check(tx_start = '0', "T0: tx_start skal vaere lav");
    check(baud_rate = 9600 and parity_mode = PAR_NONE,
          "T0: standardkonfig skal vaere 9600 og ingen paritet");

    ------------------------------------------------------------------------
    report "T1: visning og LED ved mottak (REQ_CTRL_01, REQ_CTRL_02)";
    mark := tx_cnt;
    pulse_rx(x"41");
    wait for 3 * CLK_PERIOD;
    check(hex_hi = SEG(4) and hex_lo = SEG(1), "T1: 7-segment skal vise 41");
    check(led_rx = '1', "T1: LED skal lyse etter mottak");
    wait for 500 us;
    check(led_rx = '1', "T1: LED skal fortsatt lyse etter 0.5 ms");
    wait for 700 us;
    check(led_rx = '0', "T1: LED skal vaere slukket etter 1.2 ms");
    wait_tx(mark + 1, 1 ms, "T1");
    expect_tx(mark, x"41", "T1");

    ------------------------------------------------------------------------
    report "T2: loopback (REQ_CTRL_03)";
    mark := tx_cnt;
    pulse_rx(x"5A");
    wait for 10 * CLK_PERIOD;
    check(tx_cnt = mark + 1, "T2: tegnet skal sendes innen 10 klokkeperioder");
    expect_tx(mark, x"5A", "T2");
    check(hex_hi = SEG(5) and hex_lo = SEG(10), "T2: 7-segment skal vise 5A");
    wait for 20 us;
    loopback_check(x"00", "T2 00");
    loopback_check(x"FF", "T2 FF");
    loopback_check(x"A5", "T2 A5");

    ------------------------------------------------------------------------
    report "T3: visningen endres kun ved rx_valid";
    rx_data <= x"FF";
    wait for 10 * CLK_PERIOD;
    check(hex_hi = SEG(10) and hex_lo = SEG(5),
          "T3: rx_data uten rx_valid skal ikke endre visningen");
    rx_data <= x"00";
    wait for 10 * CLK_PERIOD;

    ------------------------------------------------------------------------
    report "T4: knappetrykk sender forhandsdefinert tegn (REQ_CTRL_04)";
    sw(6) <= '0';
    wait for 10 * CLK_PERIOD;
    mark := tx_cnt;
    press_button;
    wait_tx(mark + 1, 1 ms, "T4");
    expect_tx(mark, x"41", "T4");
    check(tx_cnt = mark + 1, "T4: noyaktig ett tegn per trykk");
    check(hex_hi = SEG(10) and hex_lo = SEG(5),
          "T4: sendte tegn skal ikke vises pa 7-segment");

    ------------------------------------------------------------------------
    report "T5: knappetrykk sender streng (REQ_CTRL_05)";
    sw(6) <= '1';
    wait for 10 * CLK_PERIOD;
    mark := tx_cnt;
    press_button;
    wait_tx(mark + MSG'length, 1 ms, "T5");
    for i in 0 to MSG'length - 1 loop
      expect_tx(mark + i,
                std_logic_vector(to_unsigned(character'pos(MSG(MSG'low + i)), 8)),
                "T5 tegn " & integer'image(i));
    end loop;
    check(tx_cnt = mark + MSG'length, "T5: noyaktig hele strengen per trykk");
    sw(6) <= '0';
    wait for 10 * CLK_PERIOD;

    ------------------------------------------------------------------------
    report "T6: sendekoe, tett rekke av tegn";
    mark := tx_cnt;
    for i in 1 to 6 loop
      pulse_rx(std_logic_vector(to_unsigned(i, 8)));
      wait for CLK_PERIOD;
    end loop;
    wait_tx(mark + 6, 1 ms, "T6");
    for i in 1 to 6 loop
      expect_tx(mark + i - 1, std_logic_vector(to_unsigned(i, 8)),
                "T6 tegn " & integer'image(i));
    end loop;
    wait for 20 us;
    check(tx_cnt = mark + 6, "T6: ingen ekstra tegn skal sendes");

    ------------------------------------------------------------------------
    -- 24 tegn med to klokkeperioder mellom hvert, raskere enn TX rekker a sende.
    -- Forste tegn gar rett til TX, deretter fylles koen (16), resten forkastes.
    report "T7: full sendekoe forkaster nye tegn";
    mark := tx_cnt;
    for i in 1 to 24 loop
      pulse_rx(std_logic_vector(to_unsigned(16#10# + i, 8)));
      wait for CLK_PERIOD;
    end loop;
    wait for 200 us;
    check(tx_cnt = mark + 17,
          "T7: forventet 17 tegn sendt (1 til TX + 16 i koen), resten forkastet");
    for i in 1 to 17 loop
      expect_tx(mark + i - 1, std_logic_vector(to_unsigned(16#10# + i, 8)),
                "T7 tegn " & integer'image(i));
    end loop;

    ------------------------------------------------------------------------
    report "T8: kort knappeprell ignoreres";
    mark := tx_cnt;
    btn_send <= '0';
    wait for 200 us;
    btn_send <= '1';
    wait for 3 ms;
    check(tx_cnt = mark, "T8: prell kortere enn debounce-tiden skal ikke sende");

    ------------------------------------------------------------------------
    report "T9: baud-rate og paritet fra brytere (REQ_CTRL_06)";
    for s in 0 to 15 loop
      sw(3 downto 0) <= std_logic_vector(to_unsigned(s, 4));
      wait for 10 * CLK_PERIOD;
      if s = 0 then
        exp_baud := 9600;
      elsif s <= 10 then
        exp_baud := s * 100_000;
      else
        exp_baud := 1_000_000;
      end if;
      check(baud_rate = exp_baud,
            "T9: feil baud-rate for SW[3:0]=" & integer'image(s));
      if s <= 10 then
        check(hex_baud = SEG(s), "T9: feil baud-indeks pa HEX2 for SW[3:0]=" & integer'image(s));
      else
        check(hex_baud = SEG(10), "T9: indeks over 10 skal vises som A, SW[3:0]=" & integer'image(s));
      end if;
    end loop;
    sw(3 downto 0) <= "0000";

    check_par("00", PAR_NONE, "T9: SW[5:4]=00 skal gi ingen paritet");
    check_par("01", PAR_EVEN, "T9: SW[5:4]=01 skal gi like paritet");
    check_par("10", PAR_ODD,  "T9: SW[5:4]=10 skal gi odde paritet");
    check_par("11", PAR_NONE, "T9: SW[5:4]=11 skal gi ingen paritet");
    sw(5 downto 4) <= "00";
    wait for 10 * CLK_PERIOD;

    ------------------------------------------------------------------------
    report "T10: feil-LED-er";
    wait for 2 ms;
    rx_frame_err <= '1';
    wait until rising_edge(clk);
    rx_frame_err <= '0';
    wait for 3 * CLK_PERIOD;
    check(led_frame_err = '1', "T10: framing-LED skal lyse");
    check(led_parity_err = '0' and led_rx = '0',
          "T10: andre LED-er skal vaere slukket ved framing error");
    wait for 1200 us;
    check(led_frame_err = '0', "T10: framing-LED skal slukke igjen");

    rx_parity_err <= '1';
    wait until rising_edge(clk);
    rx_parity_err <= '0';
    wait for 3 * CLK_PERIOD;
    check(led_parity_err = '1', "T10: paritets-LED skal lyse");
    check(led_frame_err = '0' and led_rx = '0',
          "T10: andre LED-er skal vaere slukket ved paritetsfeil");
    wait for 1200 us;
    check(led_parity_err = '0', "T10: paritets-LED skal slukke igjen");

    ------------------------------------------------------------------------
    report "T11: reset tommer sendekoen";
    mark := tx_cnt;
    for i in 1 to 5 loop
      pulse_rx(std_logic_vector(to_unsigned(16#20# + i, 8)));
      wait for CLK_PERIOD;
    end loop;
    wait for 20 * CLK_PERIOD;
    reset <= '1';
    wait for 5 * CLK_PERIOD;
    reset <= '0';
    wait for 1000 * CLK_PERIOD;
    check(tx_cnt = mark + 1, "T11: tegn i koen skal forkastes av reset");
    check(hex_hi = SEG(0) and hex_lo = SEG(0), "T11: 7-segment skal vise 00 etter reset");
    check(led_rx = '0', "T11: LED skal vaere slukket etter reset");

    ------------------------------------------------------------------------
    wait for 100 * CLK_PERIOD;
    if errors = 0 then
      report "tb_ctrl: ALLE TESTER BESTATT" severity note;
    else
      report "tb_ctrl: " & integer'image(errors) & " FEIL" severity error;
    end if;
    done <= true;
    wait;
  end process p_stim;

end architecture sim;
