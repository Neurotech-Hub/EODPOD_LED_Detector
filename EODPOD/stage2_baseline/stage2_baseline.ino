/*
 * Stage 2 (ESP32-S3): OPT101 with Button-Triggered Baseline Calibration
 * Board: Waveshare ESP32-S3-Mini / S3 Zero
 *
 * Signal chain: OPT101 (pin 5, OUT) --> ESP32-S3 GPIO4 (ADC1_CH3)
 *
 * Baseline behavior:
 *   - Press the onboard BOOT button (GPIO0, active LOW) to start a 5-second
 *     calibration window. The sketch averages all ADC samples taken during
 *     that window and locks in the result as baseline_mV.
 *   - Press BOOT again at any time to re-calibrate.
 *   - On first boot, baseline_mV = 0 (uncalibrated) so the plotter shows it
 *     clearly below the live sensor trace.
 *   - During calibration, baseline_mV shows the running average each sample
 *     so the plotter trace visibly converges to the final value.
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,adc_mV,baseline_mV
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   atten <0|2|6|11>  - set ADC attenuation in dB
 *                         0 = 0..~0.8 V
 *                         2 = 0..~1.1 V
 *                         6 = 0..~1.35 V
 *                        11 = 0..~3.1 V  (default, covers full OPT101 swing)
 *   ? or h            - print help
 *   Lines starting with "#" are status/ack -- safe to ignore in Serial Plotter.
 *
 * Wiring (OPT101 8-pin PDIP/SOP, TI datasheet):
 *   Pin 1  Vs (positive supply)    --> +3.3 V
 *   Pin 2  -In (op-amp inverting)  --> NC
 *   Pin 3  -V (negative supply)    --> GND
 *   Pin 4  1MΩ feedback tap        --> Pin 5 (Output)  [internal ~1 MΩ only]
 *                                        OR external R between Pin 4 and Pin 5
 *   Pin 5  Output                  --> GPIO4 (ADC input)
 *   Pin 6, 7 NC                    --> do not connect
 *   Pin 8  Common (photodiode +)   --> GND
 *   100 nF ceramic from Pin 1 (Vs) to Pin 3 (-V), close to IC.
 *
 * Board package: esp32 by Espressif (Arduino Board Manager)
 * Board target:  "ESP32S3 Dev Module" or "Waveshare ESP32-S3-Zero"
 * No extra libraries required.
 */

#include <Arduino.h>

// ── Pins ──────────────────────────────────────────────────────────────────────
static const uint8_t ADC_PIN = 4;   // GPIO4 = ADC1_CH3 on ESP32-S3

// ── Calibration parameters ────────────────────────────────────────────────────
static const uint32_t CAL_WINDOW_MS = 5000;  // 5-second averaging window
static const uint32_t DEBOUNCE_MS   = 50;    // button debounce guard

// ── Calibration state ─────────────────────────────────────────────────────────
static bool     calibrating  = false;
static uint32_t calStartMs   = 0;
static uint64_t calSum       = 0;
static uint32_t calCount     = 0;
static float    baseline_mV  = 0.0f;   // 0 = uncalibrated on first boot

// ── Button state ──────────────────────────────────────────────────────────────
static bool     lastBtnState  = HIGH;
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
  Serial.println(F("# atten 0   -> ADC_0db   range 0..~0.8 V"));
  Serial.println(F("# atten 2   -> ADC_2_5db range 0..~1.1 V"));
  Serial.println(F("# atten 6   -> ADC_6db   range 0..~1.35 V"));
  Serial.println(F("# atten 11  -> ADC_11db  range 0..~3.1 V (bench default)"));
  Serial.println(F("# ? or h    -> this help"));
  Serial.println(F("# Press BOOT button to start 5-second baseline calibration."));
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

  // Falling edge = button pressed
  if (state == LOW) {
    calibrating = true;
    calStartMs  = now;
    calSum      = 0;
    calCount    = 0;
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

  Serial.print(F("# OPT101 Stage 2 | GPIO"));
  Serial.print(ADC_PIN);
  Serial.print(F(" | "));
  Serial.println(attenLabel(currentAtten));
  printHelp();
  Serial.println(F("# baseline_mV = 0 until BOOT button is pressed."));

  // CSV header -- Serial Plotter uses this for legend labels
  Serial.println(F("time_ms,adc_mV,baseline_mV"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();
  pollButton();

  uint32_t now  = millis();
  uint32_t adcRaw = analogReadMilliVolts(ADC_PIN);
  float    adc_mV = (float)adcRaw;

  if (calibrating) {
    calSum   += adcRaw;
    calCount += 1;

    // Live running average shown as baseline during the window
    baseline_mV = (float)(calSum / calCount);

    if (now - calStartMs >= CAL_WINDOW_MS) {
      calibrating = false;
      Serial.print(F("# Calibration complete. baseline_mV = "));
      Serial.println(baseline_mV, 1);
    }
  }

  // Output 3 CSV columns -- Serial Plotter plots adc_mV and baseline_mV
  Serial.print(now);
  Serial.print(',');
  Serial.print(adc_mV, 1);
  Serial.print(',');
  Serial.println(baseline_mV, 1);
}
