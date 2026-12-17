-- ============================================================================
-- ctrl.vhd
-- Kontrollmodul for UART.
--
--   REQ_CTRL_01  viser ASCII-koden (hex) til mottatt tegn på HEX1:HEX0
--   REQ_CTRL_02  tenner LED i kort tid (LED_TIME_MS) ved mottak
--   REQ_CTRL_03  loopback: mottatt tegn sendes tilbake umiddelbart
--   REQ_CTRL_04  forhåndsdefinert tegn ('A') sendes ved knappetrykk
--   REQ_CTRL_05  forhåndsdefinert streng (13 tegn) sendes ved knappetrykk
--   REQ_CTRL_06  baud-rate justeres under kjøring med SW[3:0]:
--                0 = 9600 bit/s, 1..10 = 100 kbit/s ... 1 Mbit/s (steg 100k)
--   (REQ_RX_08 / REQ_TX_05) paritet velges med SW[5:4]:
--                00 = ingen, 01 = like, 10 = odde
--
--   SW[6] velger hva KEY1 sender: 0 = ett tegn, 1 = hele strengen.
--
-- Alt som skal sendes legges i en liten sendekø (16 byte). Det gjør at
-- loopback ikke mister tegn når tegn kommer tett, og at strengen kan
-- sendes samtidig som det kommer inn tegn.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.uart_pkg.all;

entity ctrl is
  generic (
    CLK_FREQ    : positive := 50_000_000;
    LED_TIME_MS : positive := 100;
    DEBOUNCE_MS : positive := 10
  );
  port (
    clk           : in  std_logic;
    reset         : in  std_logic;                     -- aktiv høy
    -- Fra RX
    rx_data       : in  std_logic_vector(7 downto 0);
    rx_valid      : in  std_logic;
    rx_frame_err  : in  std_logic;
    rx_parity_err : in  std_logic;
    -- Mot TX
    tx_data       : out std_logic_vector(7 downto 0);
    tx_start      : out std_logic;
    tx_busy       : in  std_logic;
    -- Brukergrensesnitt (DE10-Lite)
    btn_send      : in  std_logic;                     -- KEY1, aktiv lav
    sw            : in  std_logic_vector(9 downto 0);
    -- Konfigurasjon mot RX og TX
    baud_rate     : out baud_t;
    parity_mode   : out std_logic_vector(1 downto 0);
    -- Display og LED
    hex_hi        : out std_logic_vector(7 downto 0);  -- ASCII, øvre nibble
    hex_lo        : out std_logic_vector(7 downto 0);  -- ASCII, nedre nibble
    hex_baud      : out std_logic_vector(7 downto 0);  -- valgt baud-indeks
    led_rx        : out std_logic;
    led_frame_err : out std_logic;
    led_parity_err: out std_logic
  );
end entity ctrl;

architecture rtl of ctrl is

  constant LED_CYCLES : positive := (CLK_FREQ / 1000) * LED_TIME_MS;
  constant DEB_CYCLES : positive := (CLK_FREQ / 1000) * DEBOUNCE_MS;

  constant CHAR_BTN   : std_logic_vector(7 downto 0) := x"41";   -- 'A'
  constant MSG        : string := "HELLO FPGA!" & CR & LF;       -- 13 tegn

  constant FIFO_DEPTH : positive := 16;
  type fifo_t is array (0 to FIFO_DEPTH - 1) of std_logic_vector(7 downto 0);

  -- Synkronisering av asynkrone innganger
  signal sw_meta, sw_sync   : std_logic_vector(9 downto 0) := (others => '0');
  signal btn_meta, btn_sync : std_logic := '0';

  -- Knapp
  signal deb_cnt    : integer range 0 to DEB_CYCLES := 0;
  signal btn_stable : std_logic := '0';
  signal press      : std_logic := '0';

  -- Sendekø
  signal mem        : fifo_t;
  signal wr_ptr     : integer range 0 to FIFO_DEPTH - 1 := 0;
  signal rd_ptr     : integer range 0 to FIFO_DEPTH - 1 := 0;
  signal count      : integer range 0 to FIFO_DEPTH := 0;
  signal pend_char  : std_logic := '0';
  signal str_active : std_logic := '0';
  signal str_idx    : integer range 0 to MSG'length - 1 := 0;
  signal tx_start_i : std_logic := '0';

  -- Visning
  signal char_reg   : std_logic_vector(7 downto 0) := (others => '0');
  signal led_cnt    : integer range 0 to LED_CYCLES := 0;
  signal ferr_cnt   : integer range 0 to LED_CYCLES := 0;
  signal perr_cnt   : integer range 0 to LED_CYCLES := 0;

  -- Hex-sifre til 7-segment (aktiv lav): bit 7 = punktum, bit 6..0 = g f e d c b a
  function hex_to_7seg (nibble : std_logic_vector(3 downto 0))
    return std_logic_vector is
  begin
    case nibble is
      when x"0"   => return "11000000";
      when x"1"   => return "11111001";
      when x"2"   => return "10100100";
      when x"3"   => return "10110000";
      when x"4"   => return "10011001";
      when x"5"   => return "10010010";
      when x"6"   => return "10000010";
      when x"7"   => return "11111000";
      when x"8"   => return "10000000";
      when x"9"   => return "10010000";
      when x"A"   => return "10001000";
      when x"B"   => return "10000011";
      when x"C"   => return "11000110";
      when x"D"   => return "10100001";
      when x"E"   => return "10000110";
      when x"F"   => return "10001110";
      when others => return "11111111";
    end case;
  end function hex_to_7seg;

  -- Baud-valg: 0 -> 9600, 1..10 -> n * 100 kbit/s, større verdier -> 1 Mbit/s
  function clamp_sel (sel : unsigned(3 downto 0)) return unsigned is
  begin
    if sel > 10 then
      return to_unsigned(10, 4);
    else
      return sel;
    end if;
  end function clamp_sel;

  function baud_from_sel (sel : unsigned(3 downto 0)) return baud_t is
    variable n : natural;
  begin
    n := to_integer(clamp_sel(sel));
    if n = 0 then
      return 9600;
    else
      return n * 100_000;
    end if;
  end function baud_from_sel;

  function msg_byte (idx : natural) return std_logic_vector is
  begin
    return std_logic_vector(to_unsigned(character'pos(MSG(MSG'low + idx)), 8));
  end function msg_byte;

begin

  -- --------------------------------------------------------------------------
  -- Konfigurasjon fra brytere
  -- --------------------------------------------------------------------------
  baud_rate <= baud_from_sel(unsigned(sw_sync(3 downto 0)));

  parity_mode <= PAR_EVEN when sw_sync(5 downto 4) = "01" else
                 PAR_ODD  when sw_sync(5 downto 4) = "10" else
                 PAR_NONE;

  -- --------------------------------------------------------------------------
  -- Visning
  -- --------------------------------------------------------------------------
  hex_hi   <= hex_to_7seg(char_reg(7 downto 4));
  hex_lo   <= hex_to_7seg(char_reg(3 downto 0));
  hex_baud <= hex_to_7seg(std_logic_vector(clamp_sel(unsigned(sw_sync(3 downto 0)))));

  led_rx         <= '1' when led_cnt  /= 0 else '0';
  led_frame_err  <= '1' when ferr_cnt /= 0 else '0';
  led_parity_err <= '1' when perr_cnt /= 0 else '0';

  tx_start <= tx_start_i;

  -- --------------------------------------------------------------------------
  -- Synkronisering av brytere og knapp (KEY er aktiv lav -> inverteres)
  -- --------------------------------------------------------------------------
  p_sync : process (clk)
  begin
    if rising_edge(clk) then
      sw_meta  <= sw;
      sw_sync  <= sw_meta;
      btn_meta <= not btn_send;
      btn_sync <= btn_meta;
    end if;
  end process p_sync;

  -- --------------------------------------------------------------------------
  -- Debounce og kantdeteksjon: press = 1 klokkeperiode ved trykk
  -- --------------------------------------------------------------------------
  p_button : process (clk)
  begin
    if rising_edge(clk) then
      press <= '0';
      if reset = '1' then
        deb_cnt    <= 0;
        btn_stable <= '0';
      elsif btn_sync /= btn_stable then
        if deb_cnt = DEB_CYCLES - 1 then
          deb_cnt    <= 0;
          btn_stable <= btn_sync;
          if btn_sync = '1' then
            press <= '1';
          end if;
        else
          deb_cnt <= deb_cnt + 1;
        end if;
      else
        deb_cnt <= 0;
      end if;
    end if;
  end process p_button;

  -- --------------------------------------------------------------------------
  -- Sendekø: loopback (prioritet 1), knappetegn (2) og streng (3)
  -- --------------------------------------------------------------------------
  p_queue : process (clk)
    variable push      : boolean;
    variable pop       : boolean;
    variable from_btn  : boolean;
    variable from_str  : boolean;
    variable push_data : std_logic_vector(7 downto 0);
  begin
    if rising_edge(clk) then
      tx_start_i <= '0';

      if reset = '1' then
        wr_ptr     <= 0;
        rd_ptr     <= 0;
        count      <= 0;
        pend_char  <= '0';
        str_active <= '0';
        str_idx    <= 0;
      else
        push      := false;
        from_btn  := false;
        from_str  := false;
        push_data := (others => '0');

        if rx_valid = '1' then
          push      := true;
          push_data := rx_data;
        elsif pend_char = '1' then
          push      := true;
          from_btn  := true;
          push_data := CHAR_BTN;
        elsif str_active = '1' then
          push      := true;
          from_str  := true;
          push_data := msg_byte(str_idx);
        end if;

        if push and count = FIFO_DEPTH then
          push := false;                       -- kø full: forkast
        end if;

        pop := count /= 0 and tx_busy = '0' and tx_start_i = '0';

        if push then
          mem(wr_ptr) <= push_data;
          if wr_ptr = FIFO_DEPTH - 1 then
            wr_ptr <= 0;
          else
            wr_ptr <= wr_ptr + 1;
          end if;
          if from_btn then
            pend_char <= '0';
          end if;
          if from_str then
            if str_idx = MSG'length - 1 then
              str_idx    <= 0;
              str_active <= '0';
            else
              str_idx <= str_idx + 1;
            end if;
          end if;
        end if;

        if pop then
          tx_data    <= mem(rd_ptr);
          tx_start_i <= '1';
          if rd_ptr = FIFO_DEPTH - 1 then
            rd_ptr <= 0;
          else
            rd_ptr <= rd_ptr + 1;
          end if;
        end if;

        if push and not pop then
          count <= count + 1;
        elsif pop and not push then
          count <= count - 1;
        end if;

        -- Knappetrykk (satt sist, slik at et nytt trykk aldri går tapt)
        if press = '1' then
          if sw_sync(6) = '0' then
            pend_char <= '1';
          elsif str_active = '0' then
            str_active <= '1';
            str_idx    <= 0;
          end if;
        end if;
      end if;
    end if;
  end process p_queue;

  -- --------------------------------------------------------------------------
  -- Siste mottatte tegn og LED-timere
  -- --------------------------------------------------------------------------
  p_display : process (clk)
  begin
    if rising_edge(clk) then
      if reset = '1' then
        char_reg <= (others => '0');
        led_cnt  <= 0;
        ferr_cnt <= 0;
        perr_cnt <= 0;
      else
        if rx_valid = '1' then
          char_reg <= rx_data;
          led_cnt  <= LED_CYCLES;
        elsif led_cnt /= 0 then
          led_cnt <= led_cnt - 1;
        end if;

        if rx_frame_err = '1' then
          ferr_cnt <= LED_CYCLES;
        elsif ferr_cnt /= 0 then
          ferr_cnt <= ferr_cnt - 1;
        end if;

        if rx_parity_err = '1' then
          perr_cnt <= LED_CYCLES;
        elsif perr_cnt /= 0 then
          perr_cnt <= perr_cnt - 1;
        end if;
      end if;
    end if;
  end process p_display;

end architecture rtl;
