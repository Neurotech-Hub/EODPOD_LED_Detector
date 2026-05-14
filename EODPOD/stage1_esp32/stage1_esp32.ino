/*
 * Stage 1 (ESP32-S3): OPT101 ADC Read Unit Test
 * Board: Waveshare ESP32-S3-Mini / S3 Zero
 *
 * Signal chain: OPT101 (pin 5, OUT) --> ESP32-S3 GPIO4 (ADC1_CH3)
 *
 * OPT101 supply: 3.3 V
 *   Max output = Vs - 1.15 V = ~2.15 V  (safe for 3.3 V ADC)
 *
 * ADC config:
 *   - GPIO4 (ADC1_CH3) -- change ADC_PIN if you use a different pin
 *   - Attenuation: ADC_11db  (input range 0 .. ~3.1 V)
 *   - Resolution:  12-bit (0 .. 4095 counts, default)
 *   - analogReadMilliVolts() uses on-chip efuse calibration automatically
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,adc_mV
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   atten <0|2|6|11>  - set ADC attenuation in dB (0=0..~0.8V, 2=~1.1V, 6=~1.35V, 11=~3.1V)
 *   ?  or  h          - print help
 *   Ack lines start with "#" so they don't break the Serial Plotter.
 *
 * Wiring (OPT101 8-pin PDIP/SOP per TI datasheet, top view):
 *   Pin 1  Vs (positive supply)     --> +3.3 V
 *   Pin 2  -In (op-amp inverting)   --> NC (or external feedback only)
 *   Pin 3  -V (negative supply)     --> GND
 *   Pin 4  1MΩ feedback tap         --> Pin 5 (Output) [internal ~1 MΩ feedback]
 *                                          OR external resistor Pin4--Pin5 for higher gain
 *   Pin 5  Output                    --> ESP32 GPIO4 (ADC input)
 *   Pin 6, 7 NC                      --> do not connect
 *   Pin 8  Common (photodiode +)    --> GND typically (anode to ground)
 *   Place 100 nF ceramic from Pin 1 (Vs) to Pin 3 (-V), physically close to the IC.
 *
 * Board package: esp32 by Espressif (Arduino Board Manager)
 * Board target:  "ESP32S3 Dev Module" or "Waveshare ESP32-S3-Mini"
 * No extra libraries required.
 */

#include <Arduino.h>

// ── Pin ───────────────────────────────────────────────────────────────────────
static const uint8_t ADC_PIN = 4;   // GPIO4 = ADC1_CH3 on ESP32-S3

// ── Serial command buffer ─────────────────────────────────────────────────────
static char    serialBuf[32];
static uint8_t serialBufLen = 0;

// ── Current attenuation (kept for display; analogReadMilliVolts tracks it) ────
static adc_attenuation_t currentAtten = ADC_11db;

static const char *attenLabel(adc_attenuation_t a) {
  switch (a) {
    case ADC_0db:   return "ADC_0db  0..~0.8 V";
    case ADC_2_5db: return "ADC_2_5db 0..~1.1 V";
    case ADC_6db:   return "ADC_6db  0..~1.35 V";
    case ADC_11db:  return "ADC_11db 0..~3.1 V (default)";
    default:        return "unknown";
  }
}

static void printHelp() {
  Serial.println(F("# Attenuation settings:"));
  Serial.println(F("#   atten 0   -> ADC_0db   range 0 .. ~0.8 V"));
  Serial.println(F("#   atten 2   -> ADC_2_5db range 0 .. ~1.1 V"));
  Serial.println(F("#   atten 6   -> ADC_6db   range 0 .. ~1.35 V"));
  Serial.println(F("#   atten 11  -> ADC_11db  range 0 .. ~3.1 V  (bench default)"));
  Serial.println(F("# ? or h -> this help"));
}

static void applyAtten(int db) {
  adc_attenuation_t a;
  switch (db) {
    case 0:  a = ADC_0db;   break;
    case 2:  a = ADC_2_5db; break;
    case 6:  a = ADC_6db;   break;
    case 11: a = ADC_11db;  break;
    default:
      Serial.println(F("# unknown attenuation - use 0, 2, 6, or 11"));
      return;
  }
  analogSetPinAttenuation(ADC_PIN, a);
  currentAtten = a;
  Serial.print(F("# attenuation set: "));
  Serial.println(attenLabel(a));
}

static void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialBuf[serialBufLen] = '\0';
      serialBufLen = 0;

      char *p = serialBuf;
      while (*p == ' ') p++;
      if (*p == '\0') continue;

      if (*p == '?' || *p == 'h' || *p == 'H') {
        printHelp();
        continue;
      }

      // "atten <db>"
      if (strncasecmp(p, "atten", 5) == 0 && (p[5] == ' ' || p[5] == '\t')) {
        int db = atoi(p + 6);
        applyAtten(db);
        continue;
      }

      Serial.println(F("# unknown command - type ? for help"));
      continue;
    }
    if (serialBufLen < sizeof(serialBuf) - 1)
      serialBuf[serialBufLen++] = c;
    else
      serialBufLen = 0;
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);   // brief settle for USB CDC on ESP32-S3

  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  analogReadResolution(12);

  Serial.print(F("# OPT101 bench test | pin GPIO"));
  Serial.print(ADC_PIN);
  Serial.print(F(" | "));
  Serial.println(attenLabel(currentAtten));
  printHelp();
  Serial.println(F("time_ms,adc_mV"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();

  uint32_t t = millis();
  uint32_t mV = analogReadMilliVolts(ADC_PIN);

  Serial.print(t);
  Serial.print(',');
  Serial.println(mV);
}
