/*
 * Stage 5 (ESP32-S3): ADS1115 Threshold Comparator
 * Board: Waveshare ESP32-S3-Zero
 *
 * Signal chain: OPT101 OUT --> ADS1115 A0 (I2C via GPIO8 SDA / GPIO9 SCL)
 *
 * Extends the ADS1115 input path from stage 2.1 with Welford baseline
 * calibration, std-dev threshold, and hysteresis comparator (from stages 3-4).
 * The ESP32 internal ADC is not used.
 *
 *   threshold_mV = factor * stddev_mV  (locked at calibration; signal is centered)
 *
 *   signal_mV = adc_mV - baseline_mV
 *   Turn ON  (comp HIGH): signal_mV >  threshold_mV
 *   Turn OFF (comp LOW):  signal_mV <  threshold_mV * hyst_factor
 *
 * Calibration (BOOT button, GPIO0, active LOW):
 *   Press BOOT to open a 5-second window. Welford's online algorithm computes
 *   mean (baseline_mV) and std dev (stddev_mV) in one pass. On completion,
 *   threshold_mV is derived and the comparator is armed.
 *   Press BOOT again to re-calibrate; comparator is disarmed during window.
 *
 * Digital output: GPIO2 (OUT_PIN) -- HIGH when comparator ON, LOW when OFF.
 *
 * ADS1115 wiring:
 *   SDA  --> GPIO8        SCL  --> GPIO9
 *   ADDR --> GND  (I2C address 0x48)
 *   VDD  --> 3.3 V        GND  --> GND
 *   A0   --> OPT101 OUT
 *
 * OPT101 wiring (8-pin PDIP/SOP, TI datasheet):
 *   Pin 1  Vs  --> +3.3 V        Pin 2  -In --> NC
 *   Pin 3  -V  --> GND           Pin 4  Tap --> Pin 5 (internal 1 MΩ feedback)
 *   Pin 5  OUT --> ADS1115 A0
 *   Pin 6, 7   NC                Pin 8  COM --> GND
 *   Place 100 nF ceramic from Pin 1 to Pin 3, close to IC.
 *   GPIO2 --> indicator LED (+ 220 Ω to GND) or downstream logic.
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out,sample_us
 *
 *   comp_out is printed as threshold_mV when HIGH, 0 when LOW, so it appears
 *   at the threshold line on the plotter.
 *
 *   Samples are collected into a 50-point ring buffer (matching the Serial
 *   Plotter window width) and flushed as a block when full. Serial.print is
 *   therefore absent from the ADC sampling path, allowing the ADS1115 to run
 *   at its true configured SPS rate.
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   gain <0..5>   - ADS1115 PGA (0=±6.144 V .. 5=±0.256 V, default 3=±1.024 V)
 *   rate <0..7>   - ADS1115 data rate (0=8 SPS .. 7=860 SPS, default 7)
 *   factor <x>    - threshold multiplier x>=0 (default 1.5); threshold = x * stddev (on signal)
 *   hyst <x>      - hysteresis factor 0..1 (default 0.5)
 *   ? or h        - print help (shows current settings and calibration stats)
 *   Lines starting with "#" are status/ack -- safe to ignore in Serial Plotter.
 *
 * Required library: Adafruit ADS1X15 (install via Arduino Library Manager)
 * Board package:    esp32 by Espressif (Arduino Board Manager)
 * Board target:     ESP32S3 Dev Module (or Waveshare ESP32-S3-Mini)
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>

// ── Pins ──────────────────────────────────────────────────────────────────────
static const uint8_t SDA_PIN = 8;
static const uint8_t SCL_PIN = 9;
static const uint8_t OUT_PIN = 2;   // Comparator digital output

// ── ADS1115 ───────────────────────────────────────────────────────────────────
static Adafruit_ADS1115 ads;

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
static bool  calibrated   = false;
static float baseline_mV  = 0.0f;
static float stddev_mV    = 0.0f;
static float factor       = 2.0f;
static float threshold_mV = 0.0f;

// ── Comparator state ──────────────────────────────────────────────────────────
static bool  comp_state  = false;
static float hyst_factor = 0.5f;

// ── Button state ──────────────────────────────────────────────────────────────
static bool     lastBtnState   = HIGH;
static uint32_t lastDebounceMs = 0;

// ── Serial command buffer ─────────────────────────────────────────────────────
static char    serialBuf[32];
static uint8_t serialBufLen = 0;

// ── ADS1115 settings ──────────────────────────────────────────────────────────
static adsGain_t currentGain = GAIN_FOUR;            // ±1.024 V default
static uint16_t  currentRate = RATE_ADS1115_860SPS;

// ── Plot buffer (matches Arduino Serial Plotter window width) ─────────────────
static const uint8_t PLOT_BUF = 50;
static uint32_t buf_time_ms[PLOT_BUF];
static float    buf_adc_mV[PLOT_BUF];
static float    buf_baseline_mV[PLOT_BUF];
static float    buf_threshold_mV[PLOT_BUF];
static float    buf_signal_mV[PLOT_BUF];
static float    buf_comp_out[PLOT_BUF];
static uint32_t buf_sample_us[PLOT_BUF];   // ADC read duration in microseconds
static uint8_t  buf_idx = 0;

// ── Label helpers ─────────────────────────────────────────────────────────────
static const char *gainLabel(adsGain_t g) {
  switch (g) {
    case GAIN_TWOTHIRDS: return "GAIN_TWOTHIRDS +/-6.144 V";
    case GAIN_ONE:       return "GAIN_ONE       +/-4.096 V";
    case GAIN_TWO:       return "GAIN_TWO       +/-2.048 V";
    case GAIN_FOUR:      return "GAIN_FOUR      +/-1.024 V (default)";
    case GAIN_EIGHT:     return "GAIN_EIGHT     +/-0.512 V";
    case GAIN_SIXTEEN:   return "GAIN_SIXTEEN   +/-0.256 V";
    default:             return "unknown";
  }
}

static const char *rateLabel(uint16_t r) {
  switch (r) {
    case RATE_ADS1115_8SPS:   return "8 SPS";
    case RATE_ADS1115_16SPS:  return "16 SPS";
    case RATE_ADS1115_32SPS:  return "32 SPS";
    case RATE_ADS1115_64SPS:  return "64 SPS";
    case RATE_ADS1115_128SPS: return "128 SPS";
    case RATE_ADS1115_250SPS: return "250 SPS";
    case RATE_ADS1115_475SPS: return "475 SPS";
    case RATE_ADS1115_860SPS: return "860 SPS (default)";
    default:                  return "unknown";
  }
}

static void printHelp() {
  Serial.println(F("# --- ADS1115 ---"));
  Serial.println(F("#   gain 0    -> GAIN_TWOTHIRDS +/-6.144 V"));
  Serial.println(F("#   gain 1    -> GAIN_ONE       +/-4.096 V"));
  Serial.println(F("#   gain 2    -> GAIN_TWO       +/-2.048 V"));
  Serial.println(F("#   gain 3    -> GAIN_FOUR      +/-1.024 V (default)"));
  Serial.println(F("#   gain 4    -> GAIN_EIGHT     +/-0.512 V"));
  Serial.println(F("#   gain 5    -> GAIN_SIXTEEN   +/-0.256 V"));
  Serial.println(F("#   rate 0..7 -> 8/16/32/64/128/250/475/860 SPS (default 7=860)"));
  Serial.println(F("# --- Comparator ---"));
  Serial.println(F("#   factor <x> -> threshold = x * stddev (signal space), x>=0  (default 1.5)"));
  Serial.println(F("#   hyst <x>   -> comp OFF when signal < threshold * x  (default 0.5)"));
  Serial.println(F("# --- General ---"));
  Serial.println(F("#   ? or h            -> this help"));
  Serial.println(F("#   Press BOOT button -> start 5-second baseline calibration"));
  Serial.println(F("# --- Current settings ---"));
  Serial.print(F("# ADS1115 gain  = ")); Serial.println(gainLabel(currentGain));
  Serial.print(F("# ADS1115 rate  = ")); Serial.println(rateLabel(currentRate));
  Serial.print(F("# factor        = ")); Serial.println(factor, 3);
  Serial.print(F("# hyst_factor   = ")); Serial.println(hyst_factor, 3);
  if (calibrated) {
    Serial.print(F("# baseline_mV   = ")); Serial.print(baseline_mV, 2); Serial.println(F(" mV"));
    Serial.print(F("# stddev_mV     = ")); Serial.print(stddev_mV,   2); Serial.println(F(" mV"));
    Serial.print(F("# threshold_mV  = ")); Serial.print(threshold_mV, 2); Serial.println(F(" mV"));
  } else {
    Serial.println(F("# Not yet calibrated. Press BOOT to calibrate."));
  }
}

// ── Serial command handlers ───────────────────────────────────────────────────
static void applyGain(int idx) {
  adsGain_t g;
  switch (idx) {
    case 0: g = GAIN_TWOTHIRDS; break;
    case 1: g = GAIN_ONE;       break;
    case 2: g = GAIN_TWO;       break;
    case 3: g = GAIN_FOUR;      break;
    case 4: g = GAIN_EIGHT;     break;
    case 5: g = GAIN_SIXTEEN;   break;
    default:
      Serial.println(F("# gain index must be 0..5"));
      return;
  }
  ads.setGain(g);
  currentGain = g;
  Serial.print(F("# ADS1115 gain: ")); Serial.println(gainLabel(g));
}

static void applyRate(int idx) {
  uint16_t r;
  switch (idx) {
    case 0: r = RATE_ADS1115_8SPS;   break;
    case 1: r = RATE_ADS1115_16SPS;  break;
    case 2: r = RATE_ADS1115_32SPS;  break;
    case 3: r = RATE_ADS1115_64SPS;  break;
    case 4: r = RATE_ADS1115_128SPS; break;
    case 5: r = RATE_ADS1115_250SPS; break;
    case 6: r = RATE_ADS1115_475SPS; break;
    case 7: r = RATE_ADS1115_860SPS; break;
    default:
      Serial.println(F("# rate index must be 0..7  (0=8 SPS, 7=860 SPS)"));
      return;
  }
  ads.setDataRate(r);
  currentRate = r;
  Serial.print(F("# ADS1115 rate: ")); Serial.println(rateLabel(r));
}

static void applyFactor(float f) {
  factor       = f;
  threshold_mV = factor * stddev_mV;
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

      if (*p == '?' || *p == 'h' || *p == 'H') { printHelp(); continue; }

      if (strncasecmp(p, "gain", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        applyGain(atoi(p + 5)); continue;
      }
      if (strncasecmp(p, "rate", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        applyRate(atoi(p + 5)); continue;
      }
      if (strncasecmp(p, "factor", 6) == 0 && (p[6] == ' ' || p[6] == '\t')) {
        float f = atof(p + 7);
        if (f >= 0.0f) applyFactor(f);
        else Serial.println(F("# factor must be >= 0"));
        continue;
      }
      if (strncasecmp(p, "hyst", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        applyHyst(atof(p + 5)); continue;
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
  bool     state = digitalRead(BOOT_PIN);
  uint32_t now   = millis();

  if (state == lastBtnState) return;

  if (now - lastDebounceMs < DEBOUNCE_MS) {
    lastBtnState = state;
    return;
  }
  lastDebounceMs = now;
  lastBtnState   = state;

  if (state == LOW) {
    calibrating  = true;
    calibrated   = false;
    comp_state   = false;
    digitalWrite(OUT_PIN, LOW);
    calStartMs   = now;
    calCount     = 0;
    calMean      = 0.0;
    calM2        = 0.0;
    baseline_mV  = 0.0f;
    Serial.println(F("# Calibration started - hold still for 5 seconds..."));
  }
}

// ── ADS1115 single-shot read (blocking at configured SPS rate) ────────────────
static float readAdsMilliVolts() {
  int16_t raw = ads.readADC_SingleEnded(0);
  if (raw < 0) raw = 0;
  return ads.computeVolts(raw) * 1000.0f;
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);   // USB CDC settle on ESP32-S3

  pinMode(BOOT_PIN, INPUT_PULLUP);
  pinMode(OUT_PIN,  OUTPUT);
  digitalWrite(OUT_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  if (!ads.begin()) {
    Serial.println(F("ERROR: ADS1115 not found. Check wiring (SDA=GPIO8, SCL=GPIO9, ADDR->GND)."));
    while (true) {}
  }
  ads.setGain(GAIN_FOUR);
  ads.setDataRate(RATE_ADS1115_860SPS);

  Serial.print(F("# Stage 5 | ADS1115 A0 (I2C SDA=GPIO"));
  Serial.print(SDA_PIN);
  Serial.print(F(", SCL=GPIO"));
  Serial.print(SCL_PIN);
  Serial.print(F(") | OUT GPIO"));
  Serial.println(OUT_PIN);
  printHelp();
  Serial.println(F("# Comparator disabled until BOOT calibration completes."));
  Serial.println(F("time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out,sample_us"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();
  pollButton();

  uint32_t now       = millis();
  uint32_t t0        = micros();
  float    adc_mV    = readAdsMilliVolts();
  uint32_t sample_us = micros() - t0;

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
      threshold_mV = factor * stddev_mV;
      calibrated   = true;

      Serial.print(F("# Calibration complete."));
      Serial.print(F("  n="));           Serial.print(calCount);
      Serial.print(F("  baseline="));    Serial.print(baseline_mV, 1);
      Serial.print(F(" mV  stddev="));   Serial.print(stddev_mV, 2);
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

  float comp_out = comp_state ? threshold_mV : 0.0f;

  // ── Store sample into plot buffer ─────────────────────────────────────────
  buf_time_ms[buf_idx]      = now;
  buf_adc_mV[buf_idx]       = adc_mV;
  buf_baseline_mV[buf_idx]  = baseline_mV;
  buf_threshold_mV[buf_idx] = threshold_mV;
  buf_signal_mV[buf_idx]    = signal_mV;
  buf_comp_out[buf_idx]     = comp_out;
  buf_sample_us[buf_idx]    = sample_us;
  buf_idx++;

  // ── Flush 50-sample block to Serial when buffer is full ───────────────────
  if (buf_idx == PLOT_BUF) {
    for (uint8_t i = 0; i < PLOT_BUF; i++) {
      Serial.print(buf_time_ms[i]);
      Serial.print(',');
      Serial.print(buf_adc_mV[i], 1);
      Serial.print(',');
      Serial.print(buf_baseline_mV[i], 2);
      Serial.print(',');
      Serial.print(buf_threshold_mV[i], 2);
      Serial.print(',');
      Serial.print(buf_signal_mV[i], 1);
      Serial.print(',');
      Serial.print(buf_comp_out[i], 0);
      Serial.print(',');
      Serial.println(buf_sample_us[i]);
    }
    buf_idx = 0;
  }
}
