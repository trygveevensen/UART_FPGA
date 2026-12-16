// ============================================================================
// esp32_uart_test.ino
// Testprogram for UART-modulen på DE10-Lite (IELS3012).
// Kjører på ESP32 (Arduino-core). Kommunikasjon med FPGA over UART1,
// kommandoer og resultater over USB-seriell (115200 baud, "Newline" på).
//
// Kobling (alt 3,3 V, felles GND):
//   ESP32 TX  -> DE10-Lite GPIO[0]  (header pinne 1, FPGA RX)
//   ESP32 RX  <- DE10-Lite GPIO[1]  (header pinne 2, FPGA TX)
//   ESP32 GND -  DE10-Lite GND      (header pinne 12 eller 30)
//
// Brytere på DE10-Lite:
//   SW[3:0] baud: 0 = 9600, 1..10 = 100 kbit/s ... 1 Mbit/s
//   SW[5:4] paritet: 00 = ingen, 01 = like, 10 = odde
//   SW[6]   KEY1 sender: 0 = ett tegn ('A'), 1 = streng "HELLO FPGA!\r\n"
//
// Tester:
//   l  loopback-test (256 byte, bursts på 16)
//   r  lytt 10 s etter data fra FPGA (trykk KEY1)
//   s  automatisk sweep over baud-rater og paritet
//   x  negativ paritetstest (feil paritet skal forkastes)
//   k  break-test (framing error, deretter gjenoppretting)
//   e  send én byte (hex) og vis ekkoet, f.eks. "e 55"
// ============================================================================
#include <Arduino.h>

constexpr int FPGA_RX_PIN = 16;
constexpr int FPGA_TX_PIN = 17;


HardwareSerial FpgaSerial(1);

// ---------------------------------------------------------------------------
// Typer. Må ligge før første funksjon, ellers lager Arduino prototyper som
// ikke kjenner typene.
// ---------------------------------------------------------------------------
struct Cfg {
  uint8_t idx;   // 0 = 9600, 1..10 = idx * 100 kbit/s
  char    par;   // 'n', 'e' eller 'o'
};

struct Result {
  uint32_t sent = 0, ok = 0, wrong = 0, missing = 0;
  bool pass() const { return sent > 0 && ok == sent; }
};

Cfg cur = {0, 'n'};

const char MSG[] = "HELLO FPGA!\r\n";

uint32_t baudOf(uint8_t idx) {
  if (idx == 0) return 9600;
  if (idx > 10) idx = 10;
  return idx * 100000UL;
}

uint32_t serialCfgOf(char p) {
  switch (p) {
    case 'e': return SERIAL_8E1;
    case 'o': return SERIAL_8O1;
    default:  return SERIAL_8N1;
  }
}

void drain() {
  delay(2);
  while (FpgaSerial.available()) FpgaSerial.read();
}

void applyCfg(char parOverride = 0) {
  FpgaSerial.end();
  delay(5);
  FpgaSerial.setRxBufferSize(1024);
  FpgaSerial.begin(baudOf(cur.idx), serialCfgOf(parOverride ? parOverride : cur.par),
                   FPGA_RX_PIN, FPGA_TX_PIN);
  delay(5);
  drain();
}

void printSwitches(const Cfg &c) {
  uint8_t p = (c.par == 'e') ? 1 : (c.par == 'o') ? 2 : 0;
  Serial.printf("  SW[3:0]=%u%u%u%u (%lu bit/s)  SW[5:4]=%u%u (%s)\n",
                (c.idx >> 3) & 1, (c.idx >> 2) & 1, (c.idx >> 1) & 1, c.idx & 1,
                (unsigned long)baudOf(c.idx), (p >> 1) & 1, p & 1,
                c.par == 'e' ? "like" : c.par == 'o' ? "odde" : "ingen");
}

void printCfg() {
  Serial.printf("ESP32-konfig: %lu bit/s, paritet %c\n",
                (unsigned long)baudOf(cur.idx), cur.par);
  Serial.println("Still bryterne på DE10-Lite til:");
  printSwitches(cur);
}

// ---------------------------------------------------------------------------
// Hjelpefunksjoner
// ---------------------------------------------------------------------------
String readLine() {
  String s;
  while (true) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n') { s.trim(); return s; }
      if (c != '\r') s += c;
    }
    delay(1);
  }
}

// Tid for én ramme i mikrosekunder (11 bit: start + 8 data + paritet + stopp)
uint32_t frameUs() {
  return (uint32_t)(11ULL * 1000000ULL / baudOf(cur.idx)) + 1;
}

// Sender nBytes pseudo-tilfeldige byte i bursts og sjekker at alt ekkoes riktig
Result loopbackTest(uint32_t nBytes, uint8_t burst = 16) {
  Result r;
  uint32_t seed = 12345;
  uint8_t txb[64], rxb[64];

  drain();
  while (r.sent < nBytes) {
    uint8_t n = min<uint32_t>(burst, nBytes - r.sent);
    for (uint8_t i = 0; i < n; i++) {
      seed = seed * 1664525UL + 1013904223UL;
      txb[i] = seed >> 24;
    }
    FpgaSerial.write(txb, n);
    FpgaSerial.flush();

    uint32_t t0 = millis();
    uint32_t timeoutMs = 30 + (uint32_t)n * frameUs() / 1000 * 2;
    uint8_t got = 0;
    while (got < n && millis() - t0 < timeoutMs) {
      while (FpgaSerial.available() && got < n) rxb[got++] = FpgaSerial.read();
    }

    for (uint8_t i = 0; i < n; i++) {
      if (i >= got)              r.missing++;
      else if (rxb[i] == txb[i]) r.ok++;
      else {
        if (r.wrong == 0)
          Serial.printf("  første feil: sendte 0x%02X, fikk 0x%02X (indeks %u)\n",
                        txb[i], rxb[i], i);
        r.wrong++;
      }
    }
    r.sent += n;
    drain();
    delay(2);
  }
  return r;
}

void printResult(const char *name, const Result &r) {
  Serial.printf("%s: %s  (sendt %lu, riktig %lu, feil %lu, mangler %lu)\n",
                name, r.pass() ? "PASS" : "FAIL",
                (unsigned long)r.sent, (unsigned long)r.ok,
                (unsigned long)r.wrong, (unsigned long)r.missing);
}

void waitForEnter() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) delay(10);
  readLine();
}

// ---------------------------------------------------------------------------
// Tester
// ---------------------------------------------------------------------------
void testLoopback() {
  Serial.println("\n== Loopback-test ==");
  printCfg();
  applyCfg();
  printResult("Loopback", loopbackTest(256));
  Serial.println("Sjekk: HEX1:HEX0 viser siste tegn, LEDR0 blinker ved mottak.");
}

// Lytter etter data fra FPGA (knappetrykk på KEY1)
void testListen() {
  Serial.println("\n== Lytt etter data fra FPGA (10 s) ==");
  printCfg();
  Serial.println("Trykk KEY1 på DE10-Lite. SW6=0: forventer 'A', SW6=1: forventer strengen.");
  applyCfg();

  String got;
  uint32_t t0 = millis();
  while (millis() - t0 < 10000) {
    while (FpgaSerial.available()) got += (char)FpgaSerial.read();
    delay(1);
  }
  if (got.length() == 0) {
    Serial.println("Ingen data mottatt: FAIL");
    return;
  }
  Serial.print("Mottatt (hex):");
  for (size_t i = 0; i < got.length(); i++) Serial.printf(" %02X", (uint8_t)got[i]);
  Serial.println();

  // Godta ett eller flere trykk. Strengen kan starte midt i (forskjøvet),
  // f.eks. hvis lyttingen begynte mens forrige sending pågikk.
  bool allChar = true, allStr = false;
  for (size_t i = 0; i < got.length(); i++) if (got[i] != 'A') allChar = false;
  size_t L = strlen(MSG);
  for (size_t o = 0; o < L && !allStr; o++) {
    bool ok = true;
    for (size_t i = 0; i < got.length(); i++)
      if (got[i] != MSG[(i + o) % L]) { ok = false; break; }
    allStr = ok;
  }

  if (allChar)     Serial.printf("Knappetegn riktig (%u x 'A'): PASS\n", (unsigned)got.length());
  else if (allStr) Serial.printf("Streng riktig (%u byte): PASS\n", (unsigned)got.length());
  else             Serial.println("Uventet innhold: FAIL");
}

// Sender én byte og skriver ut alt som kommer tilbake de neste 100 ms
void testEcho(uint8_t b) {
  applyCfg();
  FpgaSerial.write(b);
  FpgaSerial.flush();
  Serial.printf("Sendte 0x%02X, mottok:", b);
  size_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 100) {
    while (FpgaSerial.available()) { Serial.printf(" %02X", FpgaSerial.read()); n++; }
  }
  Serial.printf("  (%u byte)\n", (unsigned)n);
  Serial.println("Sjekk: HEX1:HEX0 på kortet skal vise samme verdi som du sendte.");
}

// Negativ paritetstest: ESP32 bruker motsatt paritet av FPGA-en
void testParityNegative() {
  Serial.println("\n== Negativ paritetstest ==");
  if (cur.par == 'n') {
    Serial.println("Sett paritet til 'e' eller 'o' først (kommando: p e), og SW[5:4] tilsvarende.");
    return;
  }
  printCfg();
  char wrong = (cur.par == 'e') ? 'o' : 'e';
  Serial.printf("ESP32 sender med paritet '%c' mot FPGA '%c' -> alt skal forkastes.\n", wrong, cur.par);

  applyCfg(wrong);
  uint8_t buf[8] = {0x01, 0x02, 0x03, 0x41, 0x55, 0xAA, 0xF0, 0x0F};
  FpgaSerial.write(buf, sizeof(buf));
  FpgaSerial.flush();
  delay(30 + 8 * frameUs() / 1000);
  size_t echoed = 0;
  while (FpgaSerial.available()) { FpgaSerial.read(); echoed++; }
  Serial.printf("Ekko mottatt: %u byte (forventet 0): %s\n",
                (unsigned)echoed, echoed == 0 ? "PASS" : "FAIL");
  Serial.println("Sjekk: LEDR2 (paritetsfeil) skal ha lyst.");

  applyCfg();   // tilbake til riktig paritet
  printResult("Normal loopback etter feil", loopbackTest(32));
}

// Break: holder TX lav en stund. FPGA skal gi framing error (LEDR1)
// og deretter motta neste byte riktig.
void testBreak() {
  Serial.println("\n== Break-test (framing error) ==");
  printCfg();
  applyCfg();

  FpgaSerial.end();
  pinMode(FPGA_TX_PIN, OUTPUT);
  digitalWrite(FPGA_TX_PIN, LOW);
  delay(5);
  digitalWrite(FPGA_TX_PIN, HIGH);
  delay(5);
  applyCfg();

  size_t spurious = 0;
  while (FpgaSerial.available()) { FpgaSerial.read(); spurious++; }
  Serial.printf("Ekko under break: %u byte (forventet 0): %s\n",
                (unsigned)spurious, spurious == 0 ? "PASS" : "FAIL");
  Serial.println("Sjekk: LEDR1 (framing error) skal ha lyst.");
  printResult("Gjenoppretting etter break", loopbackTest(32));
}

// Sweep over baud-rater og paritet. Brukeren stiller bryterne for hver konfig.
void testSweep() {
  struct Item { uint8_t idx; char par; };
  const Item items[] = {
    {0,'n'}, {1,'n'}, {2,'n'}, {3,'n'}, {4,'n'}, {5,'n'},
    {6,'n'}, {7,'n'}, {8,'n'}, {9,'n'}, {10,'n'},
    {0,'e'}, {0,'o'}, {10,'e'}, {10,'o'}
  };
  const size_t N = sizeof(items) / sizeof(items[0]);
  bool pass[N];

  Serial.println("\n== Sweep over baud-rate og paritet ==");
  Serial.println("Still bryterne som vist, og send en tom linje (Enter) for å starte hver test.");

  for (size_t i = 0; i < N; i++) {
    cur.idx = items[i].idx;
    cur.par = items[i].par;
    Serial.printf("\n[%u/%u] Still inn:\n", (unsigned)(i + 1), (unsigned)N);
    printSwitches(cur);
    Serial.println("  Trykk Enter når klar...");
    waitForEnter();
    applyCfg();
    Result r = loopbackTest(256);
    printResult("  Loopback", r);
    pass[i] = r.pass();
  }

  Serial.println("\n== Oppsummering ==");
  uint8_t okCount = 0;
  for (size_t i = 0; i < N; i++) {
    Serial.printf("%8lu bit/s  paritet %c : %s\n",
                  (unsigned long)baudOf(items[i].idx), items[i].par, pass[i] ? "PASS" : "FAIL");
    if (pass[i]) okCount++;
  }
  Serial.printf("%u av %u konfigurasjoner bestått\n", okCount, (unsigned)N);
}

void printHelp() {
  Serial.println("\nKommandoer:");
  Serial.println("  h         hjelp");
  Serial.println("  i         vis konfigurasjon og bryterstillinger");
  Serial.println("  b <0-10>  sett baud-indeks (0 = 9600, 1..10 = 100k..1M)");
  Serial.println("  p <n|e|o> sett paritet");
  Serial.println("  l         loopback-test");
  Serial.println("  r         lytt etter data fra FPGA (KEY1)");
  Serial.println("  s         sweep over alle konfigurasjoner");
  Serial.println("  x         negativ paritetstest");
  Serial.println("  k         break-test");
  Serial.println("  e <hex>   send én byte og vis ekkoet (f.eks. e 55)");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nUART-test mot DE10-Lite");
  applyCfg();
  printHelp();
  printCfg();
}

void loop() {
  if (!Serial.available()) { delay(10); return; }
  String line = readLine();
  if (line.length() == 0) return;

  switch (line[0]) {
    case 'h': printHelp(); break;
    case 'i': printCfg(); break;
    case 'b': {
      int v = line.substring(1).toInt();
      if (v < 0 || v > 10) { Serial.println("Ugyldig indeks (0-10)"); break; }
      cur.idx = v; applyCfg(); printCfg(); break;
    }
    case 'p': {
      line.remove(0, 1); line.trim();
      if (line.length() && (line[0] == 'n' || line[0] == 'e' || line[0] == 'o')) {
        cur.par = line[0]; applyCfg(); printCfg();
      } else Serial.println("Bruk: p n | p e | p o");
      break;
    }
    case 'l': testLoopback();       break;
    case 'r': testListen();         break;
    case 's': testSweep();          break;
    case 'x': testParityNegative(); break;
    case 'k': testBreak();          break;
    case 'e': testEcho(strtol(line.substring(1).c_str(), nullptr, 16)); break;
    default:  Serial.println("Ukjent kommando (h for hjelp)");
  }
}