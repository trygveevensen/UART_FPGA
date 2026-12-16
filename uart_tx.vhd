-- ============================================================================
-- uart_tx.vhd
-- UART-sender: 1 startbit, 8 databit (LSB først), valgfri paritet, 1 stoppbit.
--
--   REQ_TX_01  standard UART-ramme
--   REQ_TX_02  baud-rate >= 9600 (settes via baud_rate-porten)
--   REQ_TX_03  lagrer kun byten som sendes (ett skiftregister)
--   REQ_TX_04  tx_busy er høy så lenge en ramme sendes
--   REQ_TX_05  paritet (like / odde / ingen)
--   REQ_TX_06  baud-rate og paritet kan endres under kjøring
--              (verdiene leses av når senderen er i IDLE, rett før en ramme)
--
-- tx_start skal være en puls på én klokkeperiode og kun gis når tx_busy = '0'.
-- Bit-tick lages med samme faseakkumulator som i RX (eksakt gjennomsnittsrate).
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use work.uart_pkg.all;

entity uart_tx is
  generic (
    CLK_FREQ : positive := 50_000_000
  );
  port (
    clk         : in  std_logic;
    reset       : in  std_logic;                     -- aktiv høy, synkron
    baud_rate   : in  baud_t;                        -- bit/s
    parity_mode : in  std_logic_vector(1 downto 0);  -- PAR_NONE/EVEN/ODD
    tx_data     : in  std_logic_vector(7 downto 0);
    tx_start    : in  std_logic;                     -- puls: start sending
    tx_busy     : out std_logic;
    tx          : out std_logic
  );
end entity uart_tx;

architecture rtl of uart_tx is

  type state_t is (IDLE, START, DATA, PARITY, STOP);
  signal state     : state_t := IDLE;

  signal acc       : natural := 0;
  signal tick      : std_logic := '0';

  signal baud_reg  : baud_t := 9600;
  signal par_reg   : std_logic_vector(1 downto 0) := PAR_NONE;
  signal par_bit   : std_logic := '0';

  signal shift_reg : std_logic_vector(7 downto 0) := (others => '1');
  signal bit_idx   : integer range 0 to 7 := 0;
  signal tx_i      : std_logic := '1';

begin

  tx      <= tx_i;
  tx_busy <= '0' when state = IDLE else '1';

  -- --------------------------------------------------------------------------
  -- Bit-tick: én tick per bitperiode. Nullstilles i IDLE.
  -- --------------------------------------------------------------------------
  p_tick : process (clk)
    variable sum : natural;
  begin
    if rising_edge(clk) then
      tick <= '0';
      if reset = '1' or state = IDLE then
        acc <= 0;
      else
        sum := acc + baud_reg;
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
  begin
    if rising_edge(clk) then
      if reset = '1' then
        state     <= IDLE;
        tx_i      <= '1';
        shift_reg <= (others => '1');
        bit_idx   <= 0;
        baud_reg  <= 9600;
        par_reg   <= PAR_NONE;
        par_bit   <= '0';
      else
        case state is

          when IDLE =>
            tx_i     <= '1';
            baud_reg <= baud_rate;
            par_reg  <= parity_mode;
            if tx_start = '1' then
              shift_reg <= tx_data;
              par_bit   <= parity_bit(tx_data, parity_mode);
              bit_idx   <= 0;
              tx_i      <= '0';                 -- startbit
              state     <= START;
            end if;

          when START =>
            if tick = '1' then
              tx_i      <= shift_reg(0);        -- databit 0
              shift_reg <= '1' & shift_reg(7 downto 1);
              bit_idx   <= 0;
              state     <= DATA;
            end if;

          when DATA =>
            if tick = '1' then
              if bit_idx = 7 then               -- siste databit ferdig
                bit_idx <= 0;
                if parity_enabled(par_reg) then
                  tx_i  <= par_bit;
                  state <= PARITY;
                else
                  tx_i  <= '1';                 -- stoppbit
                  state <= STOP;
                end if;
              else
                tx_i      <= shift_reg(0);
                shift_reg <= '1' & shift_reg(7 downto 1);
                bit_idx   <= bit_idx + 1;
              end if;
            end if;

          when PARITY =>
            if tick = '1' then
              tx_i  <= '1';                     -- stoppbit
              state <= STOP;
            end if;

          when STOP =>
            if tick = '1' then
              state <= IDLE;
            end if;

        end case;
      end if;
    end if;
  end process p_fsm;

end architecture rtl;