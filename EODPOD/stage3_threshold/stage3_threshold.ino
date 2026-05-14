/*
 * Stage 3 (ESP32-S3): OPT101 with Std Dev Threshold
 * Board: Waveshare ESP32-S3-Mini / S3 Zero
 *
 * Extends Stage 2 baseline calibration with online standard deviation
 * (Welford's algorithm) and a threshold line:
 *
 *   threshold_mV = baseline_mV + factor * stddev_mV
 *
 * Calibration (BOOT button, GPIO0):
 *   Press BOOT to open a 5-second window. Mean and std dev are computed in
 *   one pass (no sample buffer) using Welford's online algorithm. At the end
 *   of the window, baseline_mV, stddev_mV, and threshold_mV are locked in.
 *   Press BOOT again to re-calibrate at any time.
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,adc_mV,baseline_mV,threshold_mV
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   atten <0|2|6|11>   - set ADC attenuation in dB
 *   factor <value>     - set threshold multiplier (default 1.5); recalculates
 *                        threshold_mV = baseline_mV + value * stddev_mV
 *   ? or h             - print help (shows current factor and stddev)
 *   Lines starting with "#" are status/ack -- safe to ignore in plotter.
 *
 * Wiring (OPT101 8-pin PDIP/SOP, TI datasheet):
 *   Pin 1  Vs (positive supply)    --> +3.3 V
 *   Pin 2  -In (op-amp inverting)  --> NC
 *   Pin 3  -V (negative supply)    --> GND
 *   Pin 4  1MO feedback tap        --> Pin 5 (Output)  [internal ~1 MO only]
 *                                        OR external R between Pin 4 and Pin 5
 *   Pin 5  Output                  --> GPIO4 (ADC input)
 *   Pin 6, 7 NC                    --> do not connect
 *   Pin 8  Common (photodiode +)   --> GND
 *   100 nF ceramic from Pin 1 (Vs) to Pin 3 (-V), close to IC.
 *
 * Board package: esp32 by Espressif (Arduino Board Manager)
 * Board target:  "ESP32S3 Dev Module" or "Waveshare ESP32-S3-Mini"
 * No extra libraries required.
 */

#include <Arduino.h>
#include <math.h>   // sqrtf

// ── Pins ──────────────────────────────────────────────────────────────────────
static const uint8_t ADC_PIN  = 4;   // GPIO4 = ADC1_CH3 on ESP32-S3

// ── Calibration parameters ────────────────────────────────────────────────────
static const uint32_t CAL_WINDOW_MS = 5000;
static const uint32_t DEBOUNCE_MS   = 50;

// ── Welford online accumulator ────────────────────────────────────────────────
static bool     calibrating = false;
static uint32_t calStartMs  = 0;
static uint32_t calCount    = 0;
static double   calMean     = 0.0;
static double   calM2       = 0.0;

// ── Locked calibration results ────────────────────────────────────────────────
static float baseline_mV  = 0.0f;   // 0 = uncalibrated
static float stddev_mV    = 0.0f;
static float factor       = 1.5f;
static float threshold_mV = 0.0f;   // baseline + factor * stddev

// ── Button state ──────────────────────────────────────────────────────────────
static bool     lastBtnState   = HIGH;
static uint32_t lastDebounceMs = 0;

// ── Serial command buffer ─────────────────────────────────────────────────────
static char    serialBuf[32];
static uint8_t serialBufLen = 0;

// ── Attenuation ───────────────────────────────────────────────────────────────
static adc_attenuation_t currentAtten = ADC_11db;

static const char *attenLabel(adc_attenuation_t a) {
  switch (a) {
    case ADC_0db:   return "ADC_0db   0..~0.8 V";
    case ADC_2_5db: return "ADC_2_5db 0..~1.1 V";
    case ADC_6db:   return "ADC_6db   0..~1.35 V";
    case ADC_11db:  return "ADC_11db  0..~3.1 V (default)";
    default:        return "unknown";
  }
}

static void printHelp() {
  Serial.println(F("# --- Commands ---"));
  Serial.println(F("# atten 0    -> ADC_0db   range 0..~0.8 V"));
  Serial.println(F("# atten 2    -> ADC_2_5db range 0..~1.1 V"));
  Serial.println(F("# atten 6    -> ADC_6db   range 0..~1.35 V"));
  Serial.println(F("# atten 11   -> ADC_11db  range 0..~3.1 V (bench default)"));
  Serial.println(F("# factor <x> -> threshold = baseline + x * stddev"));
  Serial.println(F("# ? or h     -> this help"));
  Serial.println(F("# Press BOOT button to start 5-second baseline calibration."));
  Serial.print(F("# Current factor = "));   Serial.println(factor, 3);
  Serial.print(F("# Current stddev = "));   Serial.print(stddev_mV, 2);
  Serial.println(F(" mV"));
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

static void applyFactor(float f) {
  factor        = f;
  threshold_mV  = baseline_mV + factor * stddev_mV;
  Serial.print(F("# factor set: "));   Serial.println(factor, 3);
  Serial.print(F("# threshold_mV = ")); Serial.println(threshold_mV, 1);
}

// ── Serial command parser ─────────────────────────────────────────────────────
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

      if (strncasecmp(p, "atten", 5) == 0 && (p[5] == ' ' || p[5] == '\t')) {
        applyAtten(atoi(p + 6));
        continue;
      }

      if (strncasecmp(p, "factor", 6) == 0 && (p[6] == ' ' || p[6] == '\t')) {
        float f = atof(p + 7);
        if (f > 0.0f) {
          applyFactor(f);
        } else {
          Serial.println(F("# factor must be > 0"));
        }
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

// ── Button poll: falling-edge detect with debounce ────────────────────────────
static void pollButton() {
  bool state = digitalRead(BOOT_PIN);
  uint32_t now = millis();

  if (state == lastBtnState) return;

  if (now - lastDebounceMs < DEBOUNCE_MS) {
    lastBtnState = state;
    return;
  }
  lastDebounceMs = now;
  lastBtnState   = state;

  if (state == LOW) {
    calibrating = true;
    calStartMs  = now;
    calCount    = 0;
    calMean     = 0.0;
    calM2       = 0.0;
    Serial.println(F("# Calibration started - hold still for 5 seconds..."));
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);   // USB CDC settle on ESP32-S3

  pinMode(BOOT_PIN, INPUT_PULLUP);

  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  analogReadResolution(12);

  Serial.print(F("# OPT101 Stage 3 | GPIO"));
  Serial.print(ADC_PIN);
  Serial.print(F(" | "));
  Serial.println(attenLabel(currentAtten));
  printHelp();
  Serial.println(F("# baseline, stddev, threshold = 0 until BOOT is pressed."));

  // CSV header -- Serial Plotter uses this for legend labels
  Serial.println(F("time_ms,adc_mV,baseline_mV,threshold_mV"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();
  pollButton();

  uint32_t now    = millis();
  float    adc_mV = (float)analogReadMilliVolts(ADC_PIN);

  if (calibrating) {
    // Welford's online mean and variance (population)
    calCount++;
    double delta  = (double)adc_mV - calMean;
    calMean      += delta / (double)calCount;
    double delta2 = (double)adc_mV - calMean;
    calM2        += delta * delta2;

    // Show converging mean as live baseline during the window
    baseline_mV = (float)calMean;

    if (now - calStartMs >= CAL_WINDOW_MS) {
      calibrating  = false;
      stddev_mV    = (calCount > 1) ? sqrtf((float)(calM2 / (double)calCount)) : 0.0f;
      threshold_mV = baseline_mV + factor * stddev_mV;

      Serial.print(F("# Calibration complete."));
      Serial.print(F(" n=")); Serial.print(calCount);
      Serial.print(F("  baseline=")); Serial.print(baseline_mV, 1);
      Serial.print(F(" mV  stddev=")); Serial.print(stddev_mV, 2);
      Serial.print(F(" mV  threshold=")); Serial.print(threshold_mV, 1);
      Serial.println(F(" mV"));
    }
  }

  // 4-column CSV: Serial Plotter shows adc_mV, baseline_mV, threshold_mV
  Serial.print(now);
  Serial.print(',');
  Serial.print(adc_mV, 1);
  Serial.print(',');
  Serial.print(baseline_mV, 1);
  Serial.print(',');
  Serial.println(threshold_mV, 1);
}
