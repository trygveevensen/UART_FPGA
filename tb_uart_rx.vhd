-- ============================================================================
-- tb_uart_rx.vhd
-- Selvkontrollerende testbenk for uart_rx.
-- Tester: vanlige byte, støypuls midt i databit (majoritetsbeslutning),
-- paritetsfeil, stoppbitfeil med gjenoppretting, og endring av baud-rate og
-- paritet under kjøring.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use work.uart_pkg.all;
use work.uart_tb_pkg.all;

entity tb_uart_rx is
end entity tb_uart_rx;

architecture sim of tb_uart_rx is

  constant CLK_PERIOD : time := 20 ns;                  -- 50 MHz

  type cfg_t is record
    baud : integer;
    par  : std_logic_vector(1 downto 0);
  end record;
  type cfg_arr is array (natural range <>) of cfg_t;
  constant CFGS : cfg_arr := (
    (9600,      PAR_NONE),
    (9600,      PAR_EVEN),
    (115_200,   PAR_ODD),
    (100_000,   PAR_NONE),
    (500_000,   PAR_EVEN),
    (1_000_000, PAR_NONE),
    (1_000_000, PAR_ODD)
  );

  type byte_arr is array (natural range <>) of std_logic_vector(7 downto 0);
  constant BYTES : byte_arr := (x"41", x"55", x"00", x"FF", x"A5");

  signal clk           : std_logic := '0';
  signal reset         : std_logic := '1';
  signal rx            : std_logic := '1';
  signal baud          : baud_t := 9600;
  signal par           : std_logic_vector(1 downto 0) := PAR_NONE;
  signal rx_data       : std_logic_vector(7 downto 0);
  signal rx_valid      : std_logic;
  signal rx_frame_err  : std_logic;
  signal rx_parity_err : std_logic;

  signal valid_cnt : natural := 0;
  signal ferr_cnt  : natural := 0;
  signal perr_cnt  : natural := 0;
  signal last_data : std_logic_vector(7 downto 0) := (others => '0');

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

  dut : entity work.uart_rx
    generic map (CLK_FREQ => 50_000_000, MAJORITY => true)
    port map (
      clk => clk, reset => reset, rx => rx,
      baud_rate => baud, parity_mode => par,
      rx_data => rx_data, rx_valid => rx_valid,
      rx_frame_err => rx_frame_err, rx_parity_err => rx_parity_err);

  -- Teller pulser fra DUT
  p_mon : process (clk)
  begin
    if rising_edge(clk) then
      if rx_valid = '1' then
        valid_cnt <= valid_cnt + 1;
        last_data <= rx_data;
      end if;
      if rx_frame_err = '1' then
        ferr_cnt <= ferr_cnt + 1;
      end if;
      if rx_parity_err = '1' then
        perr_cnt <= perr_cnt + 1;
      end if;
    end if;
  end process p_mon;

  p_stim : process

    -- exp: 0 = gyldig ramme, 1 = paritetsfeil, 2 = stoppbitfeil
    procedure run_frame (
      constant data       : in std_logic_vector(7 downto 0);
      constant name       : in string;
      constant exp        : in integer;
      constant glitch_bit : in integer := -1) is
      variable v0, p0, f0 : natural;
    begin
      v0 := valid_cnt;
      p0 := perr_cnt;
      f0 := ferr_cnt;
      case exp is
        when 0      => send_frame(rx, data, baud, par, false, '1', glitch_bit);
        when 1      => send_frame(rx, data, baud, par, true,  '1');
        when others => send_frame(rx, data, baud, par, false, '0');
      end case;
      wait for 4 * CLK_PERIOD;
      case exp is
        when 0 =>
          assert valid_cnt = v0 + 1
            report name & ": rx_valid mangler" severity error;
          assert last_data = data
            report name & ": feil data mottatt" severity error;
          assert perr_cnt = p0 and ferr_cnt = f0
            report name & ": uventet feilpuls" severity error;
        when 1 =>
          assert valid_cnt = v0
            report name & ": data godtatt til tross for paritetsfeil" severity error;
          assert perr_cnt = p0 + 1
            report name & ": rx_parity_err mangler" severity error;
        when others =>
          assert valid_cnt = v0
            report name & ": data godtatt til tross for stoppbitfeil" severity error;
          assert ferr_cnt = f0 + 1
            report name & ": rx_frame_err mangler" severity error;
      end case;
    end procedure run_frame;

  begin
    reset <= '1';
    wait for 10 * CLK_PERIOD;
    reset <= '0';
    wait for 10 * CLK_PERIOD;

    for c in CFGS'range loop
      baud <= CFGS(c).baud;
      par  <= CFGS(c).par;
      wait for 4 * CLK_PERIOD;                       -- RX i IDLE overtar ny konfig
      report "Konfig: " & integer'image(CFGS(c).baud) & " bit/s, paritet "
             & std_logic'image(CFGS(c).par(1)) & std_logic'image(CFGS(c).par(0));

      for k in BYTES'range loop
        run_frame(BYTES(k), "vanlig byte", 0);
      end loop;

      run_frame(x"3C", "stoy i databit 3", 0, 3);     -- majoritetsbeslutning
      run_frame(x"C3", "stoy i databit 0", 0, 0);
      run_frame(x"81", "stoy i databit 7", 0, 7);

      if parity_enabled(CFGS(c).par) then
        run_frame(x"5A", "paritetsfeil", 1);
        run_frame(x"42", "gyldig etter paritetsfeil", 0);
      end if;

      run_frame(x"7E", "stoppbitfeil", 2);
      run_frame(x"43", "gyldig etter stoppbitfeil", 0);
    end loop;

    wait for 100 * CLK_PERIOD;
    report "tb_uart_rx ferdig" severity note;
    done <= true;
    wait;
  end process p_stim;

end architecture sim;
