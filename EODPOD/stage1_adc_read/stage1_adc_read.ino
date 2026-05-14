/*
 * Stage 1: ADS1115 ADC Read Unit Test
 *
 * Signal chain: OPT101 --> ADS1115 (A0) --> Arduino Uno (I2C)
 *
 * ADS1115 config:
 *   - Single-ended, channel A0
 *   - PGA ±1.024 V  →  1 LSB = 0.03125 mV  (blue LED peak ~700 mV ≈ 22 400 counts)
 *   - Sample rate: 860 SPS
 *
 * LED pulse (pin 9):
 *   - 1 ms HIGH / 2 ms LOW  (333 Hz)
 *   - Non-blocking via millis()
 *   - Wire: pin 9 → 220 Ω → LED anode → LED cathode → GND
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,led_state,adc_mV
 *
 * Serial commands (type in Serial Monitor, end with Enter):
 *   g0 .. g5  - set PGA full-scale (applyGainIndex in sketch)
 *   ? or h    - print gain table
 *
 * Ack lines start with "# " so you can ignore them if the plotter mis-parses.
 *
 * Required library: Adafruit ADS1X15
 *   Install via Arduino Library Manager: "Adafruit ADS1X15"
 *
 * Wiring:
 *   ADS1115 SDA  → Arduino SDA
 *   ADS1115 SCL  → Arduino SCL
 *   ADS1115 ADDR → GND  (I2C address 0x48)
 *   ADS1115 VDD  → +5V
 *   ADS1115 GND  → GND
 *   OPT101 OUT   → ADS1115 A0
 */

#include <Wire.h>
#include <Adafruit_ADS1X15.h>

// ── Hardware ──────────────────────────────────────────────────────────────────
static const uint8_t LED_PIN = 9;

// ── ADS1115 ───────────────────────────────────────────────────────────────────
Adafruit_ADS1115 ads;

// ── Serial command buffer ─────────────────────────────────────────────────────
static char     serialLineBuf[24];
static uint8_t  serialLineLen = 0;

static void printGainTable() {
  Serial.println(F("# PGA codes (send g0..g5 + Enter):"));
  Serial.println(F("#   g0  GAIN_TWOTHIRDS  +/-6.144 V"));
  Serial.println(F("#   g1  GAIN_ONE        +/-4.096 V"));
  Serial.println(F("#   g2  GAIN_TWO        +/-2.048 V"));
  Serial.println(F("#   g3  GAIN_FOUR       +/-1.024 V  (bench default for ~700 mV)"));
  Serial.println(F("#   g4  GAIN_EIGHT      +/-0.512 V"));
  Serial.println(F("#   g5  GAIN_SIXTEEN    +/-0.256 V"));
}

/** index 0..5 maps to Adafruit adsGain_t order used below */
static void applyGainIndex(uint8_t idx) {
  adsGain_t gain;
  const __FlashStringHelper *desc = F("");

  switch (idx) {
    default:
      Serial.print(F("# unknown code; use g0-g5 - type ? for table\r\n"));
      return;
    case 0:
      gain = GAIN_TWOTHIRDS;
      desc = F("GAIN_TWOTHIRDS +/-6.144 V");
      break;
    case 1:
      gain = GAIN_ONE;
      desc = F("GAIN_ONE +/-4.096 V");
      break;
    case 2:
      gain = GAIN_TWO;
      desc = F("GAIN_TWO +/-2.048 V");
      break;
    case 3:
      gain = GAIN_FOUR;
      desc = F("GAIN_FOUR +/-1.024 V");
      break;
    case 4:
      gain = GAIN_EIGHT;
      desc = F("GAIN_EIGHT +/-0.512 V");
      break;
    case 5:
      gain = GAIN_SIXTEEN;
      desc = F("GAIN_SIXTEEN +/-0.256 V");
      break;
  }
  ads.setGain(gain);
  Serial.print(F("# gain set: "));
  Serial.println(desc);
}

/** Non-blocking: collect a line (\n or \r), then interpret g0..g5 / ? / h */
static void pollSerialGainCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialLineBuf[serialLineLen] = '\0';
      serialLineLen = 0;

      char *p = serialLineBuf;
      while (*p == ' ') p++;

      if (*p == '\0') continue;

      if (*p == '?' || (*p == 'h' || *p == 'H')) {
        if (*(p + 1) == '\0' || *(p + 1) == ' ') {
          printGainTable();
        }
        continue;
      }

      if ((*p == 'g' || *p == 'G') &&
          p[1] >= '0' && p[1] <= '5' &&
          (p[2] == '\0' || p[2] == ' ' || p[2] == '\t')) {
        applyGainIndex((uint8_t)(p[1] - '0'));
      } else {
        Serial.println(F("# send g0..g5 or ? (see comments at top of sketch)"));
      }
      continue;
    }

    if (serialLineLen < sizeof(serialLineBuf) - 1)
      serialLineBuf[serialLineLen++] = c;
    else
      serialLineLen = 0;
  }
}

// ── LED pulse state ───────────────────────────────────────────────────────────
static bool     ledState    = false;
static uint32_t lastToggle  = 0;

// HIGH duration: 1 ms, LOW duration: 2 ms
static const uint32_t ON_MS  = 1;
static const uint32_t OFF_MS = 2;

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  while (!Serial) { /* wait for USB CDC on Leonardo/Micro; instant on Uno */ }

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  if (!ads.begin()) {
    Serial.println(F("ERROR: ADS1115 not found. Check wiring and I2C address."));
    while (true) { /* halt */ }
  }

  // PGA ±1.024 V  (GAIN_FOUR = 4x → ±1.024 V full-scale on ADS1115)
  // GAIN_ONE = ±4.096 V, GAIN_TWO = ±2.048 V, GAIN_FOUR = ±1.024 V
  ads.setGain(GAIN_FOUR);

  // 860 SPS — fastest rate, gives ≥1 sample per ms LED pulse
  ads.setDataRate(RATE_ADS1115_860SPS);

  // Print CSV header for Serial Plotter / Serial Monitor
  Serial.println(F("time_ms,led_state,adc_mV"));

  printGainTable();
  lastToggle = millis();
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerialGainCommands();

  uint32_t now = millis();

  // ── Non-blocking LED pulse ────────────────────────────────────────────────
  uint32_t duration = ledState ? ON_MS : OFF_MS;
  if (now - lastToggle >= duration) {
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    lastToggle = now;
  }

  // ── ADS1115 single-shot read (blocking ~1.16 ms at 860 SPS) ──────────────
  int16_t raw = ads.readADC_SingleEnded(0);   // channel A0

  // Clamp negative readings (can appear near 0 V due to noise) to 0
  if (raw < 0) raw = 0;

  // Uses current PGA from setGain()/applyGainIndex — no manual LSB table
  float adc_mV = ads.computeVolts(raw) * 1000.0f;

  // ── Serial output ─────────────────────────────────────────────────────────
  // Format: time_ms,led_state,adc_mV
  // Serial Plotter treats comma-separated values as separate traces.
  Serial.print(now);
  Serial.print(',');
  // Scale led_state to a visible range (0 or 100 mV) so it overlays cleanly
  // alongside the adc_mV trace without swamping it.
  Serial.print(ledState ? 100 : 0);
  Serial.print(',');
  Serial.println(adc_mV, 3);
  delay(50);
}
