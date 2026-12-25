/*
  Full-band radio LW / MW / SW / FM  -  Si4732-A10 + ESP32 DevKit V1 + SSD1306 OLED
  Board in Arduino IDE: "DOIT ESP32 DEVKIT V1" (esp32 by Espressif Systems)
  Libraries (Arduino Library Manager):  "PU2CLR SI4735"  and  "SSD1306Ascii"

  Encoder turn  : tune            Encoder press : change tuning step
  BAND          : next band       BW            : AM filter bandwidth
  SEEK- / SEEK+ : find the previous / next station
*/
#include <Wire.h>
#include <EEPROM.h>
#include <SI4735.h>
#include <SSD1306Ascii.h>
#include <SSD1306AsciiWire.h>

// GPIO numbers, printed as D25, D33 ... on the board (17 is printed as TX2)
const uint8_t ENC_A = 25, ENC_B = 33, ENC_SW = 32;
const uint8_t BTN_BAND = 23, BTN_BW = 18, BTN_DN = 17, BTN_UP = 4;
const uint8_t PIN_SDA = 21, PIN_SCL = 22;
const uint8_t RADIO_RST = 19;
const uint8_t OLED_ADDR = 0x3C;

struct Band {
  const char *name;
  bool fm;
  uint16_t lo, hi, freq;   // FM: 10 kHz units, AM: kHz
  uint8_t step;            // index into the step table
};

Band bands[] = {
  { "FM",   true,  8750, 10800, 10000, 1 },
  { "LW",   false,  153,   279,   198, 2 },
  { "MW",   false,  520,  1710,   999, 2 },
  { "120m", false, 2300,  2495,  2400, 1 },
  { "90m",  false, 3200,  3400,  3300, 1 },
  { "75m",  false, 3900,  4000,  3955, 1 },
  { "60m",  false, 4750,  5060,  4900, 1 },
  { "49m",  false, 5900,  6200,  6000, 1 },
  { "41m",  false, 7200,  7450,  7300, 1 },
  { "31m",  false, 9400,  9900,  9600, 1 },
  { "25m",  false, 11600, 12100, 11800, 1 },
  { "22m",  false, 13570, 13870, 13700, 1 },
  { "19m",  false, 15100, 15800, 15400, 1 },
  { "16m",  false, 17480, 17900, 17700, 1 },
  { "13m",  false, 21450, 21850, 21600, 1 },
  { "SW",   false, 1711, 26100,  9600, 1 }      // continuous coverage
};
const uint8_t BANDS = sizeof(bands) / sizeof(bands[0]);
const uint8_t FM_STEP[] = { 5, 10, 100 };       // 50 kHz, 100 kHz, 1 MHz
const uint8_t AM_STEP[] = { 1, 5, 9, 10, 100 }; // kHz
// AMCHFLT codes of the Si473x, widest first
const uint8_t BW_CODE[] = { 0, 1, 2, 3, 5, 4 };
const char *const BW_NAME[] = { "6k", "4k", "3k", "2k", "1.8k", "1k" };

SI4735 radio;
SSD1306AsciiWire oled;
volatile int8_t encTicks = 0;
portMUX_TYPE encLock = portMUX_INITIALIZER_UNLOCKED;
uint8_t band = 0, bw = 0;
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

uint8_t stepSize() {
  return bands[band].fm ? FM_STEP[bands[band].step] : AM_STEP[bands[band].step];
}

void printFreq(uint16_t f) {
  oled.setFont(lcdnums14x24);
  // right-align: this font has no space glyph, every character is 14 pixels wide
  uint8_t col = 0;
  for (uint16_t d = 10000; d > f; d /= 10) col += 14;
  if (col) oled.clear(0, col - 1, 2, 4);
  oled.setCursor(col, 2);
  if (bands[band].fm) {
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
  oled.print(bands[band].fm ? F("MHz") : F("kHz"));
}

void drawAll() {
  oled.setFont(System5x7);
  oled.setCursor(0, 0);
  oled.print(bands[band].name);
  oled.print(bands[band].fm ? F("   step ") : F("  AM step "));
  if (bands[band].fm) oled.print(stepSize() * 10); else oled.print(stepSize());
  oled.print('k');
  if (!bands[band].fm) { oled.print(F(" BW")); oled.print(BW_NAME[bw]); }
  oled.clearToEOL();
  printFreq(bands[band].freq);
}

void drawSignal() {
  radio.getCurrentReceivedSignalQuality();
  uint8_t rssi = radio.getCurrentRSSI();
  oled.setFont(System5x7);
  oled.setCursor(0, 6);
  oled.print(F("RSSI "));
  oled.print(rssi);
  oled.print(F("  SNR "));
  oled.print(radio.getCurrentSNR());
  if (bands[band].fm && radio.getCurrentPilot()) oled.print(F(" STEREO"));
  oled.clearToEOL();
  oled.setCursor(0, 7);
  for (uint8_t i = 0; i < rssi / 5 && i < 20; i++) oled.print('|');
  oled.clearToEOL();
}

void applyBand() {
  Band &b = bands[band];
  if (b.fm) {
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
  radio.setTuneFrequencyAntennaCapacitor(!b.fm && b.lo > 1710 ? 1 : 0);
  radio.setVolume(50);                 // the knob (RV1) sets the real volume
  drawAll();
}

void changed() { dirty = true; changedAt = millis(); }

void tune(int8_t n) {
  Band &b = bands[band];
  int32_t f = (int32_t)b.freq + (int32_t)n * stepSize();
  if (f > (int32_t)b.hi) f = b.lo;
  if (f < (int32_t)b.lo) f = b.hi;
  b.freq = f;
  radio.setFrequency(b.freq);
  printFreq(b.freq);
  changed();
}

void seek(uint8_t up) {
  radio.seekStationProgress(printFreq, up);
  bands[band].freq = radio.getFrequency();
  drawAll();
  changed();
}

// EEPROM: magic, band, bw, then freq + step for every band
const uint8_t MAGIC = 0xA7;
void save() {
  EEPROM.write(0, MAGIC);
  EEPROM.write(1, band);
  EEPROM.write(2, bw);
  int a = 3;
  for (uint8_t i = 0; i < BANDS; i++) {
    EEPROM.put(a, bands[i].freq); a += 2;
    EEPROM.write(a++, bands[i].step);
  }
  EEPROM.commit();
}
void load() {
  if (EEPROM.read(0) != MAGIC) return;
  band = EEPROM.read(1) % BANDS;
  bw = EEPROM.read(2) % sizeof(BW_CODE);
  int a = 3;
  for (uint8_t i = 0; i < BANDS; i++) {
    uint16_t f;
    EEPROM.get(a, f); a += 2;
    uint8_t s = EEPROM.read(a++);
    if (f >= bands[i].lo && f <= bands[i].hi) bands[i].freq = f;
    if (s < (bands[i].fm ? sizeof(FM_STEP) : sizeof(AM_STEP))) bands[i].step = s;
  }
}

void setup() {
  // Wi-Fi and Bluetooth are never started and the CPU runs slowly: less noise on AM
  setCpuFrequencyMhz(80);
  const uint8_t inputs[] = { ENC_A, ENC_B, ENC_SW, BTN_BAND, BTN_BW, BTN_DN, BTN_UP };
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);
  EEPROM.begin(3 + 3 * BANDS);         // ESP32 keeps this in flash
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
  radio.setup(RADIO_RST, bands[band].fm ? POWER_UP_FM : POWER_UP_AM);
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
    uint8_t cnt = bands[band].fm ? sizeof(FM_STEP) : sizeof(AM_STEP);
    bands[band].step = (bands[band].step + 1) % cnt;
    drawAll();
    changed();
  }
  if (pressed(BTN_BAND)) { band = (band + 1) % BANDS; applyBand(); changed(); }
  if (pressed(BTN_BW) && !bands[band].fm) {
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
