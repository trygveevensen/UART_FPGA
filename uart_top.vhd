-- ============================================================================
-- uart_top.vhd
-- Toppnivå for DE10-Lite: UART (RX + TX) og CTRL.
--
-- Portnavn følger DE10-Lite-manualen, slik at standard pinnetilordning kan
-- importeres i Quartus (Assignments -> Import Assignments).
--
--   MAX10_CLK1_50 : 50 MHz klokke
--   KEY(0)        : reset (aktiv lav)
--   KEY(1)        : send tegn / streng (SW6 velger)
--   SW(3 downto 0): baud-rate (0 = 9600, 1..10 = 100 kbit/s ... 1 Mbit/s)
--   SW(5 downto 4): paritet (00 = ingen, 01 = like, 10 = odde)
--   SW(6)         : KEY1 sender 0 = ett tegn, 1 = streng
--   GPIO(0)       : UART RX-inngang  <- TX fra mikrokontroller  (3,3 V)
--   GPIO(1)       : UART TX-utgang   -> RX på mikrokontroller   (3,3 V)
--   HEX1:HEX0     : ASCII-kode (hex) til siste mottatte tegn
--   HEX2          : valgt baud-indeks
--   LEDR(0)       : tegn mottatt
--   LEDR(1)       : framing error
--   LEDR(2)       : paritetsfeil
--   LEDR(3)       : TX opptatt
-- Husk felles jord (GND) mellom DE10-Lite og mikrokontrolleren.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use work.uart_pkg.all;

entity uart_top is
  port (
    MAX10_CLK1_50 : in    std_logic;
    KEY           : in    std_logic_vector(1 downto 0);
    SW            : in    std_logic_vector(9 downto 0);
    GPIO          : inout std_logic_vector(1 downto 0);
    HEX0          : out   std_logic_vector(7 downto 0);
    HEX1          : out   std_logic_vector(7 downto 0);
    HEX2          : out   std_logic_vector(7 downto 0);
    HEX3          : out   std_logic_vector(7 downto 0);
    HEX4          : out   std_logic_vector(7 downto 0);
    HEX5          : out   std_logic_vector(7 downto 0);
    LEDR          : out   std_logic_vector(9 downto 0)
  );
end entity uart_top;

architecture rtl of uart_top is

  signal reset         : std_logic;

  signal rx_line       : std_logic;
  signal tx_line       : std_logic;

  signal baud_rate     : baud_t;
  signal parity_mode   : std_logic_vector(1 downto 0);

  signal rx_data       : std_logic_vector(7 downto 0);
  signal rx_valid      : std_logic;
  signal rx_frame_err  : std_logic;
  signal rx_parity_err : std_logic;

  signal tx_data       : std_logic_vector(7 downto 0);
  signal tx_start      : std_logic;
  signal tx_busy       : std_logic;

  signal led_rx        : std_logic;
  signal led_frame_err : std_logic;
  signal led_par_err   : std_logic;

begin

  reset <= not KEY(0);

  -- GPIO(0) er ren inngang, GPIO(1) ren utgang, Arduino-header IO0 og IO1 (PIN_AB5 og PIN_AB6)
  rx_line <= GPIO(0);
  GPIO(0) <= 'Z';
  GPIO(1) <= tx_line;

  u_rx : entity work.uart_rx
    generic map (CLK_FREQ => 50_000_000, MAJORITY => true)
    port map (
      clk           => MAX10_CLK1_50,
      reset         => reset,
      rx            => rx_line,
      baud_rate     => baud_rate,
      parity_mode   => parity_mode,
      rx_data       => rx_data,
      rx_valid      => rx_valid,
      rx_frame_err  => rx_frame_err,
      rx_parity_err => rx_parity_err
    );

  u_tx : entity work.uart_tx
    generic map (CLK_FREQ => 50_000_000)
    port map (
      clk         => MAX10_CLK1_50,
      reset       => reset,
      baud_rate   => baud_rate,
      parity_mode => parity_mode,
      tx_data     => tx_data,
      tx_start    => tx_start,
      tx_busy     => tx_busy,
      tx          => tx_line
    );

  u_ctrl : entity work.ctrl
    generic map (CLK_FREQ => 50_000_000, LED_TIME_MS => 100, DEBOUNCE_MS => 10)
    port map (
      clk            => MAX10_CLK1_50,
      reset          => reset,
      rx_data        => rx_data,
      rx_valid       => rx_valid,
      rx_frame_err   => rx_frame_err,
      rx_parity_err  => rx_parity_err,
      tx_data        => tx_data,
      tx_start       => tx_start,
      tx_busy        => tx_busy,
      btn_send       => KEY(1),
      sw             => SW,
      baud_rate      => baud_rate,
      parity_mode    => parity_mode,
      hex_hi         => HEX1,
      hex_lo         => HEX0,
      hex_baud       => HEX2,
      led_rx         => led_rx,
      led_frame_err  => led_frame_err,
      led_parity_err => led_par_err
    );

  -- Ubrukte displayer slukket (aktiv lav)
  HEX3 <= (others => '1');
  HEX4 <= (others => '1');
  HEX5 <= (others => '1');

  LEDR(0)          <= led_rx;
  LEDR(1)          <= led_frame_err;
  LEDR(2)          <= led_par_err;
  LEDR(3)          <= tx_busy;
  LEDR(9 downto 4) <= (others => '0');

end architecture rtl;
