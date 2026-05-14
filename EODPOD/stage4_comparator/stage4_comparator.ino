/*
 * Stage 4 (ESP32-S3): OPT101 with Hysteresis Comparator Output
 * Board: Waveshare ESP32-S3-Mini / S3 Zero
 *
 * Extends Stage 3 (std dev threshold) with a hysteresis comparator:
 *
 *   signal_mV  = adc_mV - baseline_mV
 *
 *   Turn ON  (comp HIGH): signal_mV >  threshold_mV
 *   Turn OFF (comp LOW):  signal_mV <  threshold_mV * hyst_factor
 *
 *   threshold_mV = baseline_mV + factor * stddev_mV   (locked at end of 5s calibration)
 *
 * Calibration (BOOT button, GPIO0, active LOW):
 *   Press BOOT to open a 5-second window. Welford's online algorithm computes
 *   mean (baseline_mV) and std dev (stddev_mV) in one pass. On completion,
 *   threshold_mV is derived and the comparator is enabled.
 *   Press BOOT again to re-calibrate.
 *
 * Digital output: GPIO2 (OUT_PIN) -- HIGH when comparator ON, LOW when OFF.
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out
 *
 *   comp_out is printed as threshold_mV when HIGH, 0 when LOW, so it appears
 *   at the same vertical level as the threshold line on the plotter.
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   atten <0|2|6|11>  - set ADC attenuation in dB
 *   factor <x>        - threshold multiplier (default 1.5); threshold = x * stddev
 *   hyst <x>          - hysteresis factor 0..1 (default 0.5);
 *                       comp turns OFF when signal < threshold * x
 *   avg <n>           - ADC averaging sample count (default 20, range 1..200)
 *   ? or h            - print help (shows current factor, hyst, stddev, threshold)
 *   Lines starting with "#" are status/ack -- safe to ignore in Serial Plotter.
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
 *   GPIO2 --> indicator LED (+ 220 O resistor to GND) or downstream logic.
 *
 * Board package: esp32 by Espressif (Arduino Board Manager)
 * Board target:  "ESP32S3 Dev Module" or "Waveshare ESP32-S3-Mini"
 * No extra libraries required.
 */

#include <Arduino.h>
#include <math.h>   // sqrtf

// ── Pins ──────────────────────────────────────────────────────────────────────
static const uint8_t ADC_PIN  = 4;   // GPIO4 = ADC1_CH3 on ESP32-S3
static const uint8_t OUT_PIN  = 2;   // Comparator digital output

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
static bool  calibrated   = false;   // guard: comp stays LOW until first cal
static float baseline_mV  = 0.0f;
static float stddev_mV    = 0.0f;
static float factor       = 1.5f;
static float threshold_mV = 0.0f;   // baseline + factor * stddev_mV

// ── Comparator state ──────────────────────────────────────────────────────────
static bool  comp_state   = false;
static float hyst_factor  = 0.5f;   // comp OFF when signal < threshold * hyst

// ── Button state ──────────────────────────────────────────────────────────────
static bool     lastBtnState   = HIGH;
static uint32_t lastDebounceMs = 0;

// ── Serial command buffer ─────────────────────────────────────────────────────
static char    serialBuf[32];
static uint8_t serialBufLen = 0;

// ── Attenuation ───────────────────────────────────────────────────────────────
static adc_attenuation_t currentAtten = ADC_11db;
static const uint16_t ADC_AVG_MIN = 1;
static const uint16_t ADC_AVG_MAX = 500;
static uint16_t adcAvgSamples = 20;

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
  Serial.println(F("# factor <x> -> threshold = x * stddev  (default 1.5)"));
  Serial.println(F("# hyst <x>   -> comp OFF when signal < threshold*x  (default 0.5)"));
  Serial.println(F("# avg <n>    -> ADC averaging sample count (1..200, default 20)"));
  Serial.println(F("# ? or h     -> this help"));
  Serial.println(F("# Press BOOT button to start 5-second baseline calibration."));
  Serial.print(F("# factor      = ")); Serial.println(factor, 3);
  Serial.print(F("# hyst_factor = ")); Serial.println(hyst_factor, 3);
  Serial.print(F("# avg_samples = ")); Serial.println(adcAvgSamples);
  Serial.print(F("# stddev_mV   = ")); Serial.print(stddev_mV, 2); Serial.println(F(" mV"));
  Serial.print(F("# threshold   = ")); Serial.print(threshold_mV, 2); Serial.println(F(" mV"));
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
  Serial.print(F("# factor set: "));      Serial.println(factor, 3);
  Serial.print(F("# threshold_mV = "));   Serial.println(threshold_mV, 2);
}

static void applyHyst(float h) {
  if (h < 0.0f || h > 1.0f) {
    Serial.println(F("# hyst must be between 0.0 and 1.0"));
    return;
  }
  hyst_factor = h;
  Serial.print(F("# hyst_factor set: ")); Serial.println(hyst_factor, 3);
  Serial.print(F("# comp OFF below: "));  Serial.print(threshold_mV * hyst_factor, 2);
  Serial.println(F(" mV (signal)"));
}

static void applyAvgSamples(int n) {
  if (n < (int)ADC_AVG_MIN || n > (int)ADC_AVG_MAX) {
    Serial.print(F("# avg must be between "));
    Serial.print(ADC_AVG_MIN);
    Serial.print(F(" and "));
    Serial.println(ADC_AVG_MAX);
    return;
  }
  adcAvgSamples = (uint16_t)n;
  Serial.print(F("# avg_samples set: "));
  Serial.println(adcAvgSamples);
}

static float readAveragedAdcMilliVolts() {
  uint32_t sum_mV = 0;
  for (uint16_t i = 0; i < adcAvgSamples; ++i) {
    sum_mV += (uint32_t)analogReadMilliVolts(ADC_PIN);
  }
  return (float)sum_mV / (float)adcAvgSamples;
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
        if (f > 0.0f) applyFactor(f);
        else Serial.println(F("# factor must be > 0"));
        continue;
      }
      if (strncasecmp(p, "hyst", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        applyHyst(atof(p + 5));
        continue;
      }
      if (strncasecmp(p, "avg", 3) == 0 && (p[3] == ' ' || p[3] == '\t')) {
        applyAvgSamples(atoi(p + 4));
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
    calibrated  = false;   // disarm comparator during re-calibration
    comp_state  = false;
    digitalWrite(OUT_PIN, LOW);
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
  pinMode(OUT_PIN,  OUTPUT);
  digitalWrite(OUT_PIN, LOW);

  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  analogReadResolution(12);

  Serial.print(F("# OPT101 Stage 4 | ADC GPIO"));
  Serial.print(ADC_PIN);
  Serial.print(F(" | OUT GPIO"));
  Serial.print(OUT_PIN);
  Serial.print(F(" | "));
  Serial.println(attenLabel(currentAtten));
  printHelp();
  Serial.println(F("# Comparator disabled until BOOT calibration completes."));

  // CSV header -- Serial Plotter uses this for legend labels
  Serial.println(F("time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();
  pollButton();

  uint32_t now        = millis();
  uint32_t adcStartUs = micros();
  float    adc_mV     = readAveragedAdcMilliVolts();
  uint32_t adcReadUs  = micros() - adcStartUs;

  // ── Calibration window (Welford online mean + variance) ───────────────────
  if (calibrating) {
    calCount++;
    double delta  = (double)adc_mV - calMean;
    calMean      += delta / (double)calCount;
    double delta2 = (double)adc_mV - calMean;
    calM2        += delta * delta2;

    baseline_mV = (float)calMean;   // converging live mean shown during window

    if (now - calStartMs >= CAL_WINDOW_MS) {
      calibrating  = false;
      stddev_mV    = (calCount > 1) ? sqrtf((float)(calM2 / (double)calCount)) : 0.0f;
      threshold_mV = baseline_mV + factor * stddev_mV;
      calibrated   = true;

      Serial.print(F("# Calibration complete."));
      Serial.print(F(" n="));         Serial.print(calCount);
      Serial.print(F("  baseline="));  Serial.print(baseline_mV, 1);
      Serial.print(F(" mV  stddev=")); Serial.print(stddev_mV, 2);
      Serial.print(F(" mV  threshold=")); Serial.print(threshold_mV, 2);
      Serial.println(F(" mV  -- comparator armed."));
    }
  }

  // ── Hysteresis comparator (only active after first calibration) ───────────
  float signal_mV = adc_mV - baseline_mV;

  if (calibrated) {
    if (!comp_state && signal_mV > threshold_mV) {
      comp_state = true;
      digitalWrite(OUT_PIN, HIGH);
    } else if (comp_state && signal_mV < threshold_mV * hyst_factor) {
      comp_state = false;
      digitalWrite(OUT_PIN, LOW);
    }
  }

  // comp_out scaled to threshold_mV when HIGH, 0 when LOW
  // so the step sits at the threshold line on the plotter
  float comp_out = comp_state ? threshold_mV : 0.0f;

  // Timing status (ignored by Serial Plotter because line starts with '#')
  // Serial.print(F("# adc_read_us="));
  // Serial.print(adcReadUs);
  // Serial.print(F(" avg_samples="));
  // Serial.println(adcAvgSamples);

  // ── 6-column CSV serial output ────────────────────────────────────────────
  Serial.print(now);
  Serial.print(',');
  Serial.print(adc_mV, 1);
  Serial.print(',');
  Serial.print(baseline_mV, 1);
  Serial.print(',');
  Serial.print(threshold_mV, 2);
  Serial.print(',');
  Serial.print(signal_mV, 1);
  Serial.print(',');
  Serial.println(comp_out, 2);
}
