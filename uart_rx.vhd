-- ============================================================================
-- uart_rx.vhd
-- UART-mottaker: 1 startbit, 8 databit (LSB først), valgfri paritet, 1 stoppbit.
--
--   REQ_RX_01  standard UART-ramme (paritet = ingen som standard)
--   REQ_RX_02  baud-rate >= 9600 (settes via baud_rate-porten)
--   REQ_RX_03  siste mottatte byte lagres i data_reg
--   REQ_RX_04  8x oversampling, sampler midt i bitperioden
--   REQ_RX_05  rx_valid pulser når data er klar
--   REQ_RX_06  majoritetsbeslutning på 5 punktprøver (generic MAJORITY)
--   REQ_RX_08  paritetskontroll (like / odde / ingen)
--   REQ_RX_09  baud-rate og paritet kan endres under kjøring
--              (nye verdier overtas mellom to rammer, når mottakeren er i IDLE)
--
-- Tick-generator: Bresenham-aktig faseakkumulator. Gir riktig gjennomsnittlig
-- tick-rate for alle baud-rater, også når CLK_FREQ/(8*baud) ikke er et heltall
-- (f.eks. 1 Mbit/s: 6,25 klokkeperioder per tick).
--
-- Bitperioden deles i 8 ticks (os_cnt = 0..7). Midten er os_cnt = 3; de fem
-- punktprøvene tas ved os_cnt = 1..5 og avgjøres ved os_cnt = 5.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use work.uart_pkg.all;

entity uart_rx is
  generic (
    CLK_FREQ : positive := 50_000_000;
    MAJORITY : boolean  := true          -- true: 5 punktprøver, false: 1
  );
  port (
    clk           : in  std_logic;
    reset         : in  std_logic;                     -- aktiv høy, synkron
    rx            : in  std_logic;                     -- seriell inngang
    baud_rate     : in  baud_t;                        -- bit/s
    parity_mode   : in  std_logic_vector(1 downto 0);  -- PAR_NONE/EVEN/ODD
    rx_data       : out std_logic_vector(7 downto 0);  -- siste mottatte byte
    rx_valid      : out std_logic;                     -- 1 klokkeperiode
    rx_frame_err  : out std_logic;                     -- 1 klokkeperiode
    rx_parity_err : out std_logic                      -- 1 klokkeperiode
  );
end entity uart_rx;

architecture rtl of uart_rx is

  type state_t is (IDLE, START, DATA, PARITY, STOP, RESYNC);
  signal state     : state_t := IDLE;

  signal rx_sync   : std_logic_vector(1 downto 0) := (others => '1');
  signal rx_s      : std_logic;

  signal acc       : natural := 0;
  signal tick      : std_logic := '0';

  signal baud_reg  : baud_t := 9600;
  signal par_reg   : std_logic_vector(1 downto 0) := PAR_NONE;

  signal os_cnt    : integer range 0 to OVERSAMPLE - 1 := 0;
  signal bit_idx   : integer range 0 to 7 := 0;
  signal ones      : integer range 0 to 5 := 0;
  signal shift_reg : std_logic_vector(7 downto 0) := (others => '0');
  signal data_reg  : std_logic_vector(7 downto 0) := (others => '0');
  signal par_err   : std_logic := '0';

  function to_int (b : std_logic) return natural is
  begin
    if b = '1' then
      return 1;
    else
      return 0;
    end if;
  end function to_int;

begin

  rx_s    <= rx_sync(1);
  rx_data <= data_reg;

  -- --------------------------------------------------------------------------
  -- Synkroniserer den asynkrone RX-inngangen (2 flip-flops)
  -- --------------------------------------------------------------------------
  p_sync : process (clk)
  begin
    if rising_edge(clk) then
      if reset = '1' then
        rx_sync <= (others => '1');
      else
        rx_sync <= rx_sync(0) & rx;
      end if;
    end if;
  end process p_sync;

  -- --------------------------------------------------------------------------
  -- Tick-generator: én tick per 1/(8*baud) sekund. Akkumulatoren nullstilles
  -- mens linjen er idle, slik at tickene er justert mot startbitens flanke.
  -- --------------------------------------------------------------------------
  p_tick : process (clk)
    variable sum : natural;
  begin
    if rising_edge(clk) then
      tick <= '0';
      if reset = '1' or state = IDLE or state = RESYNC then
        acc <= 0;
      else
        sum := acc + baud_reg * OVERSAMPLE;
        if sum >= CLK_FREQ then
          acc  <= sum - CLK_FREQ;
          tick <= '1';
        else
          acc <= sum;
        end if;
      end if;
    end if;
  end process p_tick;

  -- --------------------------------------------------------------------------
  -- Tilstandsmaskin
  -- --------------------------------------------------------------------------
  p_fsm : process (clk)
    variable total   : natural range 0 to 5;
    variable sampled : std_logic;
    variable ready   : boolean;
  begin
    if rising_edge(clk) then
      rx_valid      <= '0';
      rx_frame_err  <= '0';
      rx_parity_err <= '0';

      if reset = '1' then
        state     <= IDLE;
        os_cnt    <= 0;
        bit_idx   <= 0;
        ones      <= 0;
        par_err   <= '0';
        baud_reg  <= 9600;
        par_reg   <= PAR_NONE;
        shift_reg <= (others => '0');
        data_reg  <= (others => '0');
      else
        case state is

          when IDLE =>
            os_cnt   <= 0;
            bit_idx  <= 0;
            par_err  <= '0';
            -- Ny konfigurasjon overtas kun mellom rammer
            baud_reg <= baud_rate;
            par_reg  <= parity_mode;
            if rx_s = '0' then
              state <= START;
            end if;

          when RESYNC =>
            -- Etter framing error: vent til linjen er høy igjen (f.eks. break)
            if rx_s = '1' then
              state <= IDLE;
            end if;

          when START | DATA | PARITY | STOP =>
            if tick = '1' then

              if os_cnt = OVERSAMPLE - 1 then
                os_cnt <= 0;
              else
                os_cnt <= os_cnt + 1;
              end if;

              if state = START then
                if os_cnt = OVERSAMPLE / 2 - 1 and rx_s = '1' then
                  state <= IDLE;                  -- falsk start (støy)
                elsif os_cnt = OVERSAMPLE - 1 then
                  state <= DATA;                  -- startbit ferdig
                end if;

              else
                ready   := false;
                sampled := '1';

                if MAJORITY then
                  case os_cnt is
                    when 1 =>
                      ones <= to_int(rx_s);
                    when 2 | 3 | 4 =>
                      ones <= ones + to_int(rx_s);
                    when 5 =>
                      total := ones + to_int(rx_s);
                      if total >= 3 then
                        sampled := '1';
                      else
                        sampled := '0';
                      end if;
                      ready := true;
                    when others =>
                      null;
                  end case;
                elsif os_cnt = OVERSAMPLE / 2 - 1 then
                  sampled := rx_s;
                  ready   := true;
                end if;

                if ready then
                  if state = DATA then
                    shift_reg <= sampled & shift_reg(7 downto 1);
                    if bit_idx = 7 then
                      if parity_enabled(par_reg) then
                        state <= PARITY;
                      else
                        state <= STOP;
                      end if;
                    else
                      bit_idx <= bit_idx + 1;
                    end if;

                  elsif state = PARITY then
                    if sampled /= parity_bit(shift_reg, par_reg) then
                      par_err <= '1';
                    end if;
                    state <= STOP;

                  else  -- STOP
                    if par_err = '1' then
                      rx_parity_err <= '1';
                    end if;
                    if sampled = '1' then
                      state <= IDLE;
                      if par_err = '0' then
                        data_reg <= shift_reg;
                        rx_valid <= '1';
                      end if;
                    else
                      rx_frame_err <= '1';
                      state        <= RESYNC;
                    end if;
                  end if;
                end if;
              end if;
            end if;

        end case;
      end if;
    end if;
  end process p_fsm;

end architecture rtl;