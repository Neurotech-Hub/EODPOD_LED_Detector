/*
 * Unit Test: MCP33151 ADC
 * Board: Adafruit ItsyBitsy 32u4 5V (ATmega32u4, 16 MHz)
 *
 * Signal chain: Variable voltage --> OPT101_OUT net --> MCP33151 AIN+
 *
 * Reads the MCP33151-xx 14-bit SAR ADC over SPI, converts the raw code
 * to millivolts, and streams results to Serial.  Useful for verifying
 * wiring, reference voltage, and ADC linearity by supplying a known
 * voltage to the OPT101_OUT test point.
 *
 * Hardware (from schematic):
 *   MCP33151 (U3)      ItsyBitsy 32u4
 *   ──────────────      ──────────────
 *   CNVST/CS  (pin 6)  --> GPIO 10 (CS)
 *   SCLK      (pin 8)  --> SCK
 *   SDO       (pin 7)  --> MISO
 *   SDI       (pin 9)  --> tied to DVIO (no BUSY mode)
 *   VREF      (pin 1)  --> LT1790-2.048 (2.048 V precision reference)
 *   AVDD      (pin 2)  --> 1.8 V  (not needed for logic, but noted)
 *   AIN+      (pin 3)  --> OPT101_OUT
 *   AIN-      (pin 4)  --> GNDA
 *   GND       (pin 5)  --> GNDA
 *   DVIO      (pin 10) --> +5VA (matches ItsyBitsy 32u4 5 V logic)
 *
 * MCP33151 SPI protocol (3-wire CS mode, no BUSY, SPI Mode 0):
 *   1. CS HIGH  → rising edge starts conversion
 *   2. Wait >= tCNV (750 ns typ / 1400 ns max for -05 variant)
 *   3. CS LOW   → MSB appears on SDO
 *   4. Clock out 16 bits (14 data + 2 don't-care)
 *   5. CS HIGH  → back to acquisition / standby
 *   Raw 14-bit code = (SPI_word >> 2) & 0x3FFF
 *
 * Serial output (115200 baud):
 *   time_ms, raw_code, voltage_mV, sample_us
 *
 * Serial commands:
 *   rate <ms>  - set print interval (default 100 ms)
 *   stats      - print min / max / mean / stddev over last window
 *   single     - take one sample and print it
 *   stream     - resume continuous streaming
 *   ?  or  h   - help
 */

#include <Arduino.h>
#include <SPI.h>

// ── Pin assignments (from schematic) ─────────────────────────────────────────
static const uint8_t ADC_CS_PIN = 28;

// ── MCP33151 constants ───────────────────────────────────────────────────────
static const float   VREF_V       = 2.048f;
static const uint8_t ADC_BITS     = 14;
static const uint16_t ADC_MAXCODE = (1U << ADC_BITS) - 1;  // 16383
static const float   MV_PER_LSB   = (VREF_V / (float)(1U << ADC_BITS)) * 1000.0f;

// ── SPI settings ─────────────────────────────────────────────────────────────
// MCP33151 supports up to 100 MHz SCLK; ATmega32u4 @ 16 MHz tops out
// at F_CPU/2 = 8 MHz.
static const SPISettings adcSPI(8000000, MSBFIRST, SPI_MODE0);

// ── Runtime state ────────────────────────────────────────────────────────────
static bool     streaming    = true;
static uint32_t printInterMs = 100;
static uint32_t lastPrintMs  = 0;

// ── Running statistics (Welford) ─────────────────────────────────────────────
static uint32_t statCount = 0;
static double   statMean  = 0.0;
static double   statM2    = 0.0;
static float    statMin   = 1e9f;
static float    statMax   = -1e9f;

// ── Serial command buffer ────────────────────────────────────────────────────
static char    cmdBuf[32];
static uint8_t cmdLen = 0;

// ── Forward declarations ─────────────────────────────────────────────────────
static uint16_t readMCP33151Raw();
static float    rawToMillivolts(uint16_t code);
static void     resetStats();
static void     feedStats(float mV);
static void     printStats();
static void     printHelp();
static void     pollSerial();

// ─────────────────────────────────────────────────────────────────────────────
// MCP33151 single-shot read
//
//  CS ──┐         ┌──────────┐      ┌──
//       └─────────┘  tCNV    └──────┘
//        (acq)     convert    read
//
// Returns 14-bit unsigned code (0 .. 16383).
// ─────────────────────────────────────────────────────────────────────────────
static uint16_t readMCP33151Raw() {
  SPI.beginTransaction(adcSPI);

  // 1. Pulse CS HIGH to start conversion
  digitalWrite(ADC_CS_PIN, HIGH);

  // 2. Wait for conversion — tCNV max = 1400 ns (-05) / 750 ns (-10).
  //    delayMicroseconds(2) guarantees tCNV is satisfied on any variant.
  delayMicroseconds(2);

  // 3. CS LOW — SDO exits Hi-Z, MSB appears
  digitalWrite(ADC_CS_PIN, LOW);

  // 4. Clock out 16 bits (14 data + 2 trailing don't-care)
  uint16_t raw = SPI.transfer16(0x0000);

  // 5. CS HIGH — back to acquisition / standby
  digitalWrite(ADC_CS_PIN, HIGH);

  SPI.endTransaction();

  // Extract 14-bit code from the upper 14 bits
  return (raw >> 2) & 0x3FFF;
}

static float rawToMillivolts(uint16_t code) {
  return (float)code * MV_PER_LSB;
}

// ── Welford online statistics ────────────────────────────────────────────────
static void resetStats() {
  statCount = 0;
  statMean  = 0.0;
  statM2    = 0.0;
  statMin   = 1e9f;
  statMax   = -1e9f;
}

static void feedStats(float mV) {
  statCount++;
  double delta  = (double)mV - statMean;
  statMean     += delta / (double)statCount;
  double delta2 = (double)mV - statMean;
  statM2       += delta * delta2;

  if (mV < statMin) statMin = mV;
  if (mV > statMax) statMax = mV;
}

static void printStats() {
  if (statCount == 0) {
    Serial.println(F("# No samples collected yet."));
    return;
  }
  float stddev = (statCount > 1)
                 ? sqrtf((float)(statM2 / (double)(statCount - 1)))
                 : 0.0f;

  Serial.println(F("# ── Statistics ──────────────────────────"));
  Serial.print(F("#  n        = ")); Serial.println(statCount);
  Serial.print(F("#  mean     = ")); Serial.print((float)statMean, 3); Serial.println(F(" mV"));
  Serial.print(F("#  stddev   = ")); Serial.print(stddev, 3);          Serial.println(F(" mV"));
  Serial.print(F("#  min      = ")); Serial.print(statMin, 3);         Serial.println(F(" mV"));
  Serial.print(F("#  max      = ")); Serial.print(statMax, 3);         Serial.println(F(" mV"));
  Serial.print(F("#  pk-pk    = ")); Serial.print(statMax - statMin, 3); Serial.println(F(" mV"));
  Serial.print(F("#  LSB size = ")); Serial.print(MV_PER_LSB, 4);     Serial.println(F(" mV"));
  Serial.println(F("# ────────────────────────────────────────"));
}

static void printHelp() {
  Serial.println(F("# ── MCP33151 ADC Unit Test ──────────────"));
  Serial.println(F("#  Board : ItsyBitsy 32u4 5V (16 MHz)"));
  Serial.println(F("#  ADC   : MCP33151 14-bit SAR, SPI"));
  Serial.print(  F("#  VREF  : ")); Serial.print(VREF_V, 3); Serial.println(F(" V (LT1790-2.048)"));
  Serial.print(  F("#  LSB   : ")); Serial.print(MV_PER_LSB, 4); Serial.println(F(" mV"));
  Serial.print(  F("#  Range : 0 .. ")); Serial.print(VREF_V * 1000.0f, 1); Serial.println(F(" mV"));
  Serial.println(F("# ── Commands ───────────────────────────"));
  Serial.print(F("#  rate <ms>   set print interval (current: "));
  Serial.print(printInterMs);
  Serial.println(F(" ms)"));
  Serial.println(F("#  single      take one sample and print"));
  Serial.println(F("#  stream      resume continuous streaming"));
  Serial.println(F("#  stats       show min/max/mean/stddev"));
  Serial.println(F("#  reset       reset statistics"));
  Serial.println(F("#  ?  or  h    this help"));
  Serial.println(F("# ───────────────────────────────────────"));
}

// ── Serial command processing ────────────────────────────────────────────────
static void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      cmdLen = 0;

      char *p = cmdBuf;
      while (*p == ' ') p++;
      if (*p == '\0') continue;

      if (*p == '?' || *p == 'h' || *p == 'H') {
        printHelp();
        continue;
      }
      if (strncasecmp(p, "rate", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        uint32_t r = (uint32_t)atol(p + 5);
        if (r == 0) r = 1;
        printInterMs = r;
        Serial.print(F("# Print interval = ")); Serial.print(printInterMs); Serial.println(F(" ms"));
        continue;
      }
      if (strncasecmp(p, "single", 6) == 0) {
        streaming = false;
        uint32_t t0   = micros();
        uint16_t code = readMCP33151Raw();
        uint32_t us   = micros() - t0;
        float    mV   = rawToMillivolts(code);
        feedStats(mV);
        Serial.print(F("# SINGLE  raw=")); Serial.print(code);
        Serial.print(F("  mV="));           Serial.print(mV, 3);
        Serial.print(F("  us="));           Serial.println(us);
        continue;
      }
      if (strncasecmp(p, "stream", 6) == 0) {
        streaming = true;
        Serial.println(F("# Streaming resumed."));
        continue;
      }
      if (strncasecmp(p, "stats", 5) == 0) {
        printStats();
        continue;
      }
      if (strncasecmp(p, "reset", 5) == 0) {
        resetStats();
        Serial.println(F("# Statistics reset."));
        continue;
      }

      Serial.println(F("# Unknown command — type ? for help"));
      continue;
    }
    if (cmdLen < sizeof(cmdBuf) - 1)
      cmdBuf[cmdLen++] = c;
    else
      cmdLen = 0;
  }
}

// ── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}   // wait for USB CDC (up to 3 s)

  pinMode(ADC_CS_PIN, OUTPUT);
  digitalWrite(ADC_CS_PIN, HIGH);          // idle: CS HIGH = acquisition

  SPI.begin();

  // MCP33151 auto-calibrates ~450 ms after power-up; give it time.
  delay(500);

  // Discard a few initial readings to let the ADC settle.
  for (int i = 0; i < 10; i++) {
    readMCP33151Raw();
    delayMicroseconds(10);
  }

  resetStats();

  Serial.println();
  printHelp();
  Serial.println(F("# Ready.  Supply voltage to OPT101_OUT and watch readings."));
  Serial.println(F("time_ms,raw_code,voltage_mV,sample_us"));
}

// ── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();

  if (!streaming) return;

  uint32_t now = millis();
  if (now - lastPrintMs < printInterMs) return;
  lastPrintMs = now;

  uint32_t t0   = micros();
  uint16_t code = readMCP33151Raw();
  uint32_t us   = micros() - t0;
  float    mV   = rawToMillivolts(code);

  feedStats(mV);

  // CSV: time_ms, raw_code, voltage_mV, sample_us
  Serial.print(now);
  Serial.print(',');
  Serial.print(code);
  Serial.print(',');
  Serial.print(mV, 3);
  Serial.print(',');
  Serial.println(us);
}
