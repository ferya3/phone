/*
  Full-band radio LW / MW / SW / FM + VHF / UHF two-way radio (receive and transmit)
  Si4732-A10 + SA818 or DRA818, V and U + ESP32 DevKit V1 + SSD1306 OLED
  Board in Arduino IDE: "DOIT ESP32 DEVKIT V1" (esp32 by Espressif Systems)
  Libraries (Arduino Library Manager):  "PU2CLR SI4735"  and  "SSD1306Ascii"

  Encoder turn  : tune            Encoder press : change tuning step
  BAND          : next band       BW            : AM filter bandwidth, squelch on VHF / UHF
  SEEK- / SEEK+ : find the previous / next station, scan on VHF / UHF (any key stops)

  PTT           : hold to talk on VHF / UHF, only inside TX_RANGE below
  BW held 1 s   : transmit power, L = 0.5 W, H = 1 W (always L after switching on)

  Set TX_RANGE to the frequencies of YOUR licence. Never transmit without an antenna.
  The PTT button is wired in series with the module's PTT line: letting go always ends the
  transmission, whatever this program does.
  A missing module is no problem: its band then shows "not fitted".
*/
#include <Wire.h>
#include <EEPROM.h>
#include <SI4735.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>

// GPIO numbers, printed as D25, D33 ... on the board (16 and 17 are printed as RX2 and TX2)
const uint8_t ENC_A = 25, ENC_B = 33, ENC_SW = 32;
const uint8_t BTN_BAND = 23, BTN_BW = 18, BTN_DN = 5, BTN_UP = 4, BTN_PTT = 12;
const uint8_t PIN_SDA = 21, PIN_SCL = 22;
const uint8_t RADIO_RST = 19;
const uint8_t OLED_ADDR = 0x3C;
// SA818 modules: one shared line to them, one line back from each
const uint8_t W_TX = 13, W_MUTE = 14;            // W_MUTE high = VHF / UHF sound off
const uint8_t V_PD = 27, V_RX = 35, V_SQ = 39;   // 39 is printed as VN
const uint8_t U_PD = 26, U_RX = 34, U_SQ = 36;   // 36 is printed as VP
const uint8_t V_HL = 16, U_HL = 17;              // open drain: low = 0.5 W, released = 1 W
const uint8_t TX_EN = 2;                         // high lets the PTT button key the module; the blue LED shows it
const uint8_t W_VOLUME = 6;                      // 1..8, loudness against the other bands

// ---- transmit limits: edit these to match your licence ----
// 10 Hz units. Default: the 2 m and 70 cm amateur segments 144-146 and 430-440 MHz.
const uint32_t TX_RANGE[][2] = { { 14400000, 14600000 }, { 43000000, 44000000 } };
const uint32_t TX_LIMIT = 60000;                 // longest single transmission, ms

enum Mode : uint8_t { AM, FM, VHF, UHF };
struct Band {
  const char *name;
  Mode mode;
  uint32_t lo, hi, freq;   // AM: kHz, FM: 10 kHz units, VHF / UHF: 10 Hz units
  uint8_t step;            // index into the step table
};

Band bands[] = {
  { "FM",   FM,  8750, 10800, 10000, 1 },
  { "LW",   AM,  153,   279,   198, 2 },
  { "MW",   AM,  520,  1710,   999, 2 },
  { "120m", AM, 2300,  2495,  2400, 1 },
  { "90m",  AM, 3200,  3400,  3300, 1 },
  { "75m",  AM, 3900,  4000,  3955, 1 },
  { "60m",  AM, 4750,  5060,  4900, 1 },
  { "49m",  AM, 5900,  6200,  6000, 1 },
  { "41m",  AM, 7200,  7450,  7300, 1 },
  { "31m",  AM, 9400,  9900,  9600, 1 },
  { "25m",  AM, 11600, 12100, 11800, 1 },
  { "22m",  AM, 13570, 13870, 13700, 1 },
  { "19m",  AM, 15100, 15800, 15400, 1 },
  { "16m",  AM, 17480, 17900, 17700, 1 },
  { "13m",  AM, 21450, 21850, 21600, 1 },
  { "SW",   AM, 1711, 26100,  9600, 1 },     // continuous coverage
  { "VHF",  VHF, 13400000, 17400000, 14500000, 2 },
  { "UHF",  UHF, 40000000, 48000000, 44600625, 2 }
};
const uint8_t BANDS = sizeof(bands) / sizeof(bands[0]);
const uint8_t FM_STEP[] = { 5, 10, 100 };       // 50 kHz, 100 kHz, 1 MHz
const uint8_t AM_STEP[] = { 1, 5, 9, 10, 100 }; // kHz
const uint32_t W_STEP[] = { 500, 625, 1250, 2500, 100000 }; // 5, 6.25, 12.5, 25 kHz, 1 MHz
const char *const W_STEP_NAME[] = { "5k", "6.25k", "12.5k", "25k", "1M" };
// AMCHFLT codes of the Si473x, widest first
const uint8_t BW_CODE[] = { 0, 1, 2, 3, 5, 4 };
const char *const BW_NAME[] = { "6k", "4k", "3k", "2k", "1.8k", "1k" };

SI4735 radio;
SSD1306AsciiWire oled;
volatile int8_t encTicks = 0;
portMUX_TYPE encLock = portMUX_INITIALIZER_UNLOCKED;
uint8_t band = 0, bw = 0, squelch = 2;    // squelch 0 = always open
bool walkieOk = false;                    // the SA818 of this band answered
bool walkieTuned = false;                 // and it accepted the frequency on the display
bool highPower = false;
int walkieRssi = 0;
bool dirty = false;
uint32_t changedAt = 0, drawnAt = 0;

void IRAM_ATTR encoderISR() {
  static uint8_t state = 0;
  static int8_t sum = 0;
  static const DRAM_ATTR int8_t T[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
  uint8_t now = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  state = ((state << 2) | now) & 15;
  sum += T[state];
  if (now == 3) {                      // resting position = one detent
    portENTER_CRITICAL_ISR(&encLock);
    if (sum >= 2) encTicks = encTicks + 1;
    if (sum <= -2) encTicks = encTicks - 1;
    portEXIT_CRITICAL_ISR(&encLock);
    sum = 0;
  }
}

bool pressed(uint8_t pin) {
  static uint64_t held = 0;
  uint64_t m = 1ULL << pin;
  if (digitalRead(pin)) { held &= ~m; return false; }
  if (held & m) return false;
  delay(20);
  if (digitalRead(pin)) return false;
  held |= m;
  return true;
}

bool isWalkie() { return bands[band].mode >= VHF; }

uint8_t stepCount(uint8_t i) {
  const Band &b = bands[i];
  if (b.mode >= VHF) return sizeof(W_STEP) / sizeof(W_STEP[0]);
  return b.mode == FM ? sizeof(FM_STEP) : sizeof(AM_STEP);
}

uint32_t stepSize() {
  const Band &b = bands[band];
  if (b.mode >= VHF) return W_STEP[b.step];
  return b.mode == FM ? FM_STEP[b.step] : AM_STEP[b.step];
}

// ---- SA818 modules -------------------------------------------------------
// Sends one command and waits for the line that starts with "expect".
// Returns the number after it, or -1 when the module does not answer.
int walkieAsk(const char *cmd, const char *expect, uint16_t wait) {
  while (Serial2.available()) Serial2.read();
  Serial2.print(cmd);
  Serial2.print("\r\n");
  char line[40];
  uint8_t n = 0;
  for (uint32_t t = millis(); millis() - t < wait; ) {
    if (!Serial2.available()) { delay(1); continue; }
    char c = Serial2.read();
    if (c != '\r' && c != '\n') { if (n < sizeof(line) - 1) line[n++] = c; continue; }
    line[n] = 0;
    n = 0;
    if (strncmp(line, expect, strlen(expect)) != 0) continue;
    const char *p = line + strlen(expect);
    while (*p == ' ' || *p == ':' || *p == '=') p++;
    return isdigit((unsigned char)*p) ? atoi(p) : -1;
  }
  return -1;
}

bool walkieSet() {
  // simplex: the same frequency for transmit and receive, no CTCSS tone
  char f[12], cmd[56];
  uint32_t u = (bands[band].freq + 5) / 10;      // 100 Hz units, 4 decimals
  snprintf(f, sizeof(f), "%lu.%04lu", (unsigned long)(u / 10000), (unsigned long)(u % 10000));
  // 1 = 25 kHz channel, the only width that every SA818 / DRA818 version accepts
  snprintf(cmd, sizeof(cmd), "AT+DMOSETGROUP=1,%s,%s,0000,%u,0000", f, f, squelch);
  walkieTuned = walkieAsk(cmd, "+DMOSETGROUP", 600) == 0;
  return walkieTuned;
}

bool walkieOpen() {                              // SQ goes low while a signal is heard
  return digitalRead(bands[band].mode == VHF ? V_SQ : U_SQ) == LOW;
}

void walkieOff() {
  digitalWrite(TX_EN, LOW);
  walkieTuned = false;
  digitalWrite(W_MUTE, HIGH);
  digitalWrite(V_PD, LOW);
  digitalWrite(U_PD, LOW);
}

bool walkieOn() {
  bool v = bands[band].mode == VHF;
  walkieOff();
  Serial2.end();
  Serial2.begin(9600, SERIAL_8N1, v ? V_RX : U_RX, W_TX);
  digitalWrite(v ? V_PD : U_PD, HIGH);
  delay(500);                                    // start-up time from the datasheet
  bool ok = false;
  for (uint8_t i = 0; i < 3 && !ok; i++) ok = walkieAsk("AT+DMOCONNECT", "+DMOCONNECT", 500) == 0;
  if (!ok) { walkieOff(); return false; }
  char cmd[24];
  snprintf(cmd, sizeof(cmd), "AT+DMOSETVOLUME=%u", W_VOLUME);
  walkieAsk(cmd, "+DMOSETVOLUME", 500);
  walkieAsk("AT+SETFILTER=0,0,0", "+DMOSETFILTER", 500);
  if (!v) {                                      // SA818-U reaches 480 MHz, DRA818U only 470
    Band &b = bands[band];
    uint32_t f = b.freq;
    b.freq = 47500000;
    b.hi = walkieSet() ? 48000000 : 47000000;
    b.freq = f > b.hi ? b.hi : f;
    printFreq(b.freq);
  }
  return walkieSet();
}
// --------------------------------------------------------------------------

void printFreq(uint16_t f) { printFreq((uint32_t)f); }   // form used by the seek callback

void printFreq(uint32_t f) {
  oled.setFont(lcdnums14x24);
  // right-align: this font has no space glyph, every character is 14 pixels wide
  uint8_t col = 0;
  if (isWalkie()) {                    // 145.500: 7 characters fill the 98 pixels before "MHz"
    char t[12];
    snprintf(t, sizeof(t), "%lu.%03lu", (unsigned long)(f / 100000), (unsigned long)(f % 100000 / 100));
    oled.setCursor(0, 2);
    oled.print(t);
    oled.clearToEOL();
    oled.setFont(System5x7);
    oled.setCursor(104, 4);
    oled.print(F("MHz"));
    return;
  }
  for (uint16_t d = 10000; d > f; d /= 10) col += 14;
  if (col) oled.clear(0, col - 1, 2, 4);
  oled.setCursor(col, 2);
  if (bands[band].mode == FM) {
    oled.print(f / 100);
    oled.print('.');
    if (f % 100 < 10) oled.print('0');
    oled.print(f % 100);
  } else {
    oled.print(f);
  }
  oled.clearToEOL();
  oled.setFont(System5x7);
  oled.setCursor(104, 4);
  oled.print(bands[band].mode == FM ? F("MHz") : F("kHz"));
}

void drawAll() {
  oled.setFont(System5x7);
  oled.setCursor(0, 0);
  oled.print(bands[band].name);
  if (isWalkie()) {
    oled.print(F(" step "));
    oled.print(W_STEP_NAME[bands[band].step]);
    oled.print(F(" SQ"));
    oled.print(squelch);
    oled.print(highPower ? F(" H") : F(" L"));
  } else {
    bool fm = bands[band].mode == FM;
    oled.print(fm ? F("   step ") : F("  AM step "));
    oled.print(fm ? stepSize() * 10 : stepSize());
    oled.print('k');
    if (!fm) { oled.print(F(" BW")); oled.print(BW_NAME[bw]); }
  }
  oled.clearToEOL();
  printFreq(bands[band].freq);
}

void drawWalkie() {
  oled.setFont(System5x7);
  oled.setCursor(0, 6);
  if (!walkieOk) {
    oled.print(F("Module not fitted"));
    oled.clearToEOL();
    oled.setCursor(0, 7);
    oled.clearToEOL();
    return;
  }
  int v = walkieAsk("RSSI?", "RSSI", 100);       // DRA818 has no such command: keep the old value
  if (v >= 0) walkieRssi = v;
  oled.print(F("RSSI "));
  oled.print(walkieRssi);
  oled.print(walkieOpen() ? F("  RECEIVING") : F("  quiet"));
  oled.clearToEOL();
  oled.setCursor(0, 7);
  for (uint8_t i = 0; i < walkieRssi / 7 && i < 20; i++) oled.print('|');
  oled.clearToEOL();
}

void message(const char *t) {
  oled.setFont(System5x7);
  oled.setCursor(0, 6);
  oled.print(t);
  oled.clearToEOL();
  oled.setCursor(0, 7);
  oled.clearToEOL();
}

bool txAllowed() {
  if (!isWalkie() || !walkieOk || !walkieTuned) return false;
  for (const auto &t : TX_RANGE) if (bands[band].freq >= t[0] && bands[band].freq <= t[1]) return true;
  return false;
}

bool pttDown() {                                 // released only after 30 ms without contact
  for (uint8_t i = 0; i < 6; i++) { if (!digitalRead(BTN_PTT)) return true; delay(5); }
  return false;
}

void transmit() {
  digitalWrite(W_MUTE, HIGH);
  if (!txAllowed()) {
    message(walkieOk ? "TX OFF on this freq" : "Module not fitted");
    while (pttDown()) delay(10);
    return;
  }
  digitalWrite(bands[band].mode == VHF ? V_HL : U_HL, highPower ? HIGH : LOW);
  message("TRANSMIT");
  digitalWrite(TX_EN, HIGH);
  uint32_t t0 = millis(), shown = 0;
  while (pttDown() && millis() - t0 < TX_LIMIT) {
    delay(5);
    if ((millis() - t0) / 1000 == shown) continue;
    shown++;
    oled.setCursor(66, 6);
    oled.print((TX_LIMIT / 1000) - shown);
    oled.print(F(" s "));
  }
  digitalWrite(TX_EN, LOW);
  if (pttDown()) {
    message("TIME OUT: let go PTT");
    while (pttDown()) delay(10);
  }
}

void drawSignal() {
  if (isWalkie()) { drawWalkie(); return; }
  radio.getCurrentReceivedSignalQuality();
  uint8_t rssi = radio.getCurrentRSSI();
  oled.setFont(System5x7);
  oled.setCursor(0, 6);
  oled.print(F("RSSI "));
  oled.print(rssi);
  oled.print(F("  SNR "));
  oled.print(radio.getCurrentSNR());
  if (bands[band].mode == FM && radio.getCurrentPilot()) oled.print(F(" STEREO"));
  oled.clearToEOL();
  oled.setCursor(0, 7);
  for (uint8_t i = 0; i < rssi / 5 && i < 20; i++) oled.print('|');
  oled.clearToEOL();
}

void applyBand() {
  Band &b = bands[band];
  if (isWalkie()) {
    radio.setAudioMute(true);
    drawAll();
    walkieRssi = 0;
    walkieOk = walkieOn();
    return;
  }
  walkieOff();
  if (b.mode == FM) {
    radio.setFM(b.lo, b.hi, b.freq, stepSize());
    radio.setSeekFmLimits(b.lo, b.hi);
    radio.setSeekFmSpacing(10);
  } else {
    radio.setAM(b.lo, b.hi, b.freq, stepSize());
    radio.setBandwidth(BW_CODE[bw], 1);
    radio.setSeekAmLimits(b.lo, b.hi);
    radio.setSeekAmSpacing(b.hi <= 1710 ? 9 : 5);
  }
  // Antenna capacitor: automatic for FM and for the ferrite coil (LW/MW), 1 on SW.
  // Must come after setFM()/setAM(): the library encodes it for the active mode.
  radio.setTuneFrequencyAntennaCapacitor(b.mode == AM && b.lo > 1710 ? 1 : 0);
  radio.setAudioMute(false);
  radio.setVolume(53);                 // the knob (RV1) sets the real volume
  drawAll();
}

void changed() { dirty = true; changedAt = millis(); }

void tune(int8_t n) {
  Band &b = bands[band];
  int32_t f = (int32_t)b.freq + (int32_t)n * (int32_t)stepSize();
  if (f > (int32_t)b.hi) f = b.lo;
  if (f < (int32_t)b.lo) f = b.hi;
  b.freq = f;
  printFreq(b.freq);
  if (isWalkie()) { if (walkieOk) walkieSet(); }
  else radio.setFrequency(b.freq);
  changed();
}

bool anyKey() {
  return !digitalRead(ENC_SW) || !digitalRead(BTN_BAND) || !digitalRead(BTN_BW) || !digitalRead(BTN_DN) || !digitalRead(BTN_UP) || !digitalRead(BTN_PTT);
}

// Steps through the band until the squelch opens. Any key stops it.
void walkieScan(bool up) {
  if (!walkieOk) return;
  Band &b = bands[band];
  uint8_t keep = squelch;
  if (!squelch) squelch = 1;                     // scanning needs a closed squelch
  digitalWrite(W_MUTE, HIGH);
  while (anyKey()) delay(10);                    // wait until the button is let go
  delay(30);
  for (uint32_t i = 0, n = (b.hi - b.lo) / stepSize(); i <= n && !anyKey(); i++) {
    if (up) b.freq = b.freq + stepSize() > b.hi ? b.lo : b.freq + stepSize();
    else b.freq = b.freq < b.lo + stepSize() ? b.hi : b.freq - stepSize();
    printFreq(b.freq);
    walkieSet();
    delay(120);                                  // time for the squelch to decide
    if (walkieOpen()) break;
  }
  while (anyKey()) delay(10);
  if (squelch != keep) { squelch = keep; walkieSet(); }
  drawAll();
  changed();
}

void seek(uint8_t up) {
  if (isWalkie()) { walkieScan(up == SEEK_UP); return; }
  radio.seekStationProgress(printFreq, up);
  bands[band].freq = radio.getFrequency();
  drawAll();
  changed();
}

// EEPROM: magic, band, bw, squelch, then freq + step for every band
const uint8_t MAGIC = 0xA8;
void save() {
  EEPROM.write(0, MAGIC);
  EEPROM.write(1, band);
  EEPROM.write(2, bw);
  EEPROM.write(3, squelch);
  int a = 4;
  for (uint8_t i = 0; i < BANDS; i++) {
    EEPROM.put(a, bands[i].freq); a += 4;
    EEPROM.write(a++, bands[i].step);
  }
  EEPROM.commit();
}
void load() {
  if (EEPROM.read(0) != MAGIC) return;
  band = EEPROM.read(1) % BANDS;
  bw = EEPROM.read(2) % sizeof(BW_CODE);
  squelch = EEPROM.read(3) % 9;
  int a = 4;
  for (uint8_t i = 0; i < BANDS; i++) {
    uint32_t f;
    EEPROM.get(a, f); a += 4;
    uint8_t s = EEPROM.read(a++);
    if (f >= bands[i].lo && f <= bands[i].hi) bands[i].freq = f;
    if (s < stepCount(i)) bands[i].step = s;
  }
}

void setup() {
  digitalWrite(TX_EN, LOW);            // first of all: no transmitting
  pinMode(TX_EN, OUTPUT);
  // Wi-Fi and Bluetooth are never started and the CPU runs slowly: less noise on AM
  setCpuFrequencyMhz(80);
  const uint8_t inputs[] = { ENC_A, ENC_B, ENC_SW, BTN_BAND, BTN_BW, BTN_DN, BTN_UP, BTN_PTT };
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);
  pinMode(V_SQ, INPUT);
  pinMode(U_SQ, INPUT);
  pinMode(W_MUTE, OUTPUT);
  pinMode(V_PD, OUTPUT);
  pinMode(U_PD, OUTPUT);
  digitalWrite(V_HL, LOW);
  digitalWrite(U_HL, LOW);
  pinMode(V_HL, OUTPUT_OPEN_DRAIN);
  pinMode(U_HL, OUTPUT_OPEN_DRAIN);
  walkieOff();                         // both modules asleep
  EEPROM.begin(4 + 5 * BANDS);         // ESP32 keeps this in flash
  Wire.begin(PIN_SDA, PIN_SCL);
  oled.begin(&Adafruit128x64, OLED_ADDR);
  oled.setFont(System5x7);
  oled.clear();

  digitalWrite(RADIO_RST, HIGH);
  if (radio.getDeviceI2CAddress(RADIO_RST) == 0) {
    oled.print(F("Si4732 not found!\nCheck solder, 3.3V,\nSDA, SCL and RST"));
    while (true) delay(1000);
  }
  load();
  // the crystal oscillator is used by default (XOSCEN_CRYSTAL)
  radio.setup(RADIO_RST, bands[band].mode == AM ? POWER_UP_AM : POWER_UP_FM);
  applyBand();

  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);
}

void loop() {
  portENTER_CRITICAL(&encLock);
  int8_t n = encTicks;
  encTicks = 0;
  portEXIT_CRITICAL(&encLock);
  if (n) tune(n);

  if (pressed(ENC_SW)) {
    bands[band].step = (bands[band].step + 1) % stepCount(band);
    drawAll();
    changed();
  }
  if (pressed(BTN_BAND)) { band = (band + 1) % BANDS; applyBand(); changed(); }
  // sound of the SA818 passes only while its squelch is open (or always at SQ0)
  digitalWrite(W_MUTE, !(isWalkie() && walkieOk && (squelch == 0 || walkieOpen())));

  if (isWalkie() && !digitalRead(BTN_PTT)) transmit();

  bool bwKey = pressed(BTN_BW);
  if (bwKey && isWalkie()) {
    uint32_t t = millis();
    while (!digitalRead(BTN_BW) && millis() - t < 1000) delay(5);
    if (!digitalRead(BTN_BW)) highPower = !highPower;
    else { squelch = (squelch + 1) % 9; if (walkieOk) walkieSet(); }
    drawAll();
    changed();
  } else if (bwKey && bands[band].mode == AM) {
    bw = (bw + 1) % sizeof(BW_CODE);
    radio.setBandwidth(BW_CODE[bw], 1);
    drawAll();
    changed();
  }
  if (pressed(BTN_DN)) seek(SEEK_DOWN);
  if (pressed(BTN_UP)) seek(SEEK_UP);

  if (millis() - drawnAt > 500) { drawnAt = millis(); drawSignal(); }
  if (dirty && millis() - changedAt > 5000) { dirty = false; save(); }   // spare the flash
}
