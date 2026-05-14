/*
 * Stage 2.1 (ESP32-S3): Internal ADC vs ADS1115 Comparison
 * Board: Waveshare ESP32-S3-Zero
 *
 * Signal chain:
 *   OPT101 OUT --> GPIO4       (ESP32-S3 internal 12-bit ADC, ADC1_CH3)
 *              --> ADS1115 A0  (16-bit ADC, I2C via GPIO8 SDA / GPIO9 SCL)
 *
 * Both ADCs read the same OPT101 output each loop iteration.
 * BOOT button triggers a 5-second Welford baseline calibration for both ADCs.
 *
 * OPT101 supply: 3.3 V (max output ~2.15 V, safe for both ADC inputs at 3.3 V)
 *
 * ADS1115 wiring:
 *   SDA  --> GPIO8        SCL  --> GPIO9
 *   ADDR --> GND  (I2C address 0x48)
 *   VDD  --> 3.3 V        GND  --> GND
 *   A0   --> OPT101 OUT   (also connected to GPIO4)
 *
 * OPT101 wiring (8-pin PDIP/SOP, TI datasheet):
 *   Pin 1  Vs  --> +3.3 V        Pin 2  -In --> NC
 *   Pin 3  -V  --> GND           Pin 4  Tap --> Pin 5 (internal 1 MΩ feedback)
 *   Pin 5  OUT --> GPIO4  AND  ADS1115 A0
 *   Pin 6, 7   NC                Pin 8  COM --> GND
 *   Place 100 nF ceramic from Pin 1 to Pin 3, close to IC.
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,esp_mV,ads_mV,esp_baseline,ads_baseline,diff_mV
 *
 *   diff_mV = esp_mV - ads_mV  (real-time agreement between the two ADCs)
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   atten <0|2|6|11>  - ESP32 internal ADC attenuation in dB
 *   gain <0..5>       - ADS1115 PGA (0=±6.144 V .. 5=±0.256 V, default 3=±1.024 V)
 *   rate <0..7>       - ADS1115 data rate index (0=8 SPS .. 7=860 SPS, default 7)
 *   avg <n>           - ESP32 ADC averaging count (1..500, default 20)
 *   ? or h            - print help and current calibration stats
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
static const uint8_t ADC_PIN = 4;   // GPIO4 = ADC1_CH3
static const uint8_t SDA_PIN = 8;
static const uint8_t SCL_PIN = 9;

// ── ADS1115 ───────────────────────────────────────────────────────────────────
static Adafruit_ADS1115 ads;

// ── Calibration parameters ────────────────────────────────────────────────────
static const uint32_t CAL_WINDOW_MS = 5000;
static const uint32_t DEBOUNCE_MS   = 50;

// ── Calibration state ─────────────────────────────────────────────────────────
static bool     calibrating = false;
static uint32_t calStartMs  = 0;

// Welford accumulators -- ESP32 internal ADC
static uint32_t espCalCount = 0;
static double   espCalMean  = 0.0;
static double   espCalM2    = 0.0;

// Welford accumulators -- ADS1115
static uint32_t adsCalCount = 0;
static double   adsCalMean  = 0.0;
static double   adsCalM2    = 0.0;

// ── Locked calibration results ────────────────────────────────────────────────
static bool  calibrated     = false;
static float espBaseline_mV = 0.0f;
static float espStddev_mV   = 0.0f;
static float adsBaseline_mV = 0.0f;
static float adsStddev_mV   = 0.0f;

// ── Button state ──────────────────────────────────────────────────────────────
static bool     lastBtnState   = HIGH;
static uint32_t lastDebounceMs = 0;

// ── Serial command buffer ─────────────────────────────────────────────────────
static char    serialBuf[32];
static uint8_t serialBufLen = 0;

// ── ESP32 ADC settings ────────────────────────────────────────────────────────
static adc_attenuation_t currentAtten  = ADC_11db;
static const uint16_t    ADC_AVG_MIN   = 1;
static const uint16_t    ADC_AVG_MAX   = 500;
static uint16_t          adcAvgSamples = 20;

// ── ADS1115 settings ──────────────────────────────────────────────────────────
static adsGain_t currentGain = GAIN_FOUR;            // ±1.024 V default
static uint16_t  currentRate = RATE_ADS1115_860SPS;  // fastest default

// ── Label helpers ─────────────────────────────────────────────────────────────
static const char *attenLabel(adc_attenuation_t a) {
  switch (a) {
    case ADC_0db:   return "ADC_0db   0..~0.8 V";
    case ADC_2_5db: return "ADC_2_5db 0..~1.1 V";
    case ADC_6db:   return "ADC_6db   0..~1.35 V";
    case ADC_11db:  return "ADC_11db  0..~3.1 V (default)";
    default:        return "unknown";
  }
}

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
  Serial.println(F("# --- ESP32 Internal ADC ---"));
  Serial.println(F("#   atten 0   -> ADC_0db   0..~0.8 V"));
  Serial.println(F("#   atten 2   -> ADC_2_5db 0..~1.1 V"));
  Serial.println(F("#   atten 6   -> ADC_6db   0..~1.35 V"));
  Serial.println(F("#   atten 11  -> ADC_11db  0..~3.1 V (default)"));
  Serial.println(F("#   avg <n>   -> averaging count (1..500, default 20)"));
  Serial.println(F("# --- ADS1115 ---"));
  Serial.println(F("#   gain 0    -> GAIN_TWOTHIRDS +/-6.144 V"));
  Serial.println(F("#   gain 1    -> GAIN_ONE       +/-4.096 V"));
  Serial.println(F("#   gain 2    -> GAIN_TWO       +/-2.048 V"));
  Serial.println(F("#   gain 3    -> GAIN_FOUR      +/-1.024 V (default)"));
  Serial.println(F("#   gain 4    -> GAIN_EIGHT     +/-0.512 V"));
  Serial.println(F("#   gain 5    -> GAIN_SIXTEEN   +/-0.256 V"));
  Serial.println(F("#   rate 0..7 -> 8/16/32/64/128/250/475/860 SPS (default 7=860)"));
  Serial.println(F("# --- General ---"));
  Serial.println(F("#   ? or h               -> this help"));
  Serial.println(F("#   Press BOOT button    -> start 5-second baseline calibration"));
  Serial.println(F("# --- Current settings ---"));
  Serial.print(F("# ESP32 atten  = ")); Serial.println(attenLabel(currentAtten));
  Serial.print(F("# ESP32 avg    = ")); Serial.println(adcAvgSamples);
  Serial.print(F("# ADS1115 gain = ")); Serial.println(gainLabel(currentGain));
  Serial.print(F("# ADS1115 rate = ")); Serial.println(rateLabel(currentRate));
  if (calibrated) {
    Serial.println(F("# --- Last calibration ---"));
    Serial.print(F("# ESP baseline = ")); Serial.print(espBaseline_mV, 2); Serial.println(F(" mV"));
    Serial.print(F("# ESP stddev   = ")); Serial.print(espStddev_mV,   2); Serial.println(F(" mV"));
    Serial.print(F("# ADS baseline = ")); Serial.print(adsBaseline_mV, 2); Serial.println(F(" mV"));
    Serial.print(F("# ADS stddev   = ")); Serial.print(adsStddev_mV,   2); Serial.println(F(" mV"));
    Serial.print(F("# Offset (ESP-ADS) = "));
    Serial.print(espBaseline_mV - adsBaseline_mV, 2);
    Serial.println(F(" mV"));
  } else {
    Serial.println(F("# Not yet calibrated. Press BOOT to calibrate."));
  }
}

// ── Serial command handlers ───────────────────────────────────────────────────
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
  Serial.print(F("# ESP32 atten: ")); Serial.println(attenLabel(a));
}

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

static void applyAvgSamples(int n) {
  if (n < (int)ADC_AVG_MIN || n > (int)ADC_AVG_MAX) {
    Serial.print(F("# avg must be "));
    Serial.print(ADC_AVG_MIN);
    Serial.print(F(".."));
    Serial.println(ADC_AVG_MAX);
    return;
  }
  adcAvgSamples = (uint16_t)n;
  Serial.print(F("# ESP32 avg_samples: ")); Serial.println(adcAvgSamples);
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

      if (strncasecmp(p, "atten", 5) == 0 && (p[5] == ' ' || p[5] == '\t')) {
        applyAtten(atoi(p + 6)); continue;
      }
      if (strncasecmp(p, "gain", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        applyGain(atoi(p + 5)); continue;
      }
      if (strncasecmp(p, "rate", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        applyRate(atoi(p + 5)); continue;
      }
      if (strncasecmp(p, "avg", 3) == 0 && (p[3] == ' ' || p[3] == '\t')) {
        applyAvgSamples(atoi(p + 4)); continue;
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
    calibrating    = true;
    calibrated     = false;
    calStartMs     = now;
    espCalCount    = 0; espCalMean = 0.0; espCalM2 = 0.0;
    adsCalCount    = 0; adsCalMean = 0.0; adsCalM2 = 0.0;
    espBaseline_mV = 0.0f;
    adsBaseline_mV = 0.0f;
    Serial.println(F("# Calibration started - hold still for 5 seconds..."));
  }
}

// ── ESP32 averaged ADC read ───────────────────────────────────────────────────
static float readEspMilliVolts() {
  uint32_t sum = 0;
  for (uint16_t i = 0; i < adcAvgSamples; ++i)
    sum += (uint32_t)analogReadMilliVolts(ADC_PIN);
  return (float)sum / (float)adcAvgSamples;
}

// ── ADS1115 single-shot read (blocking at configured SPS rate) ────────────────
static float readAdsMilliVolts() {
  int16_t raw = ads.readADC_SingleEnded(0);
  if (raw < 0) raw = 0;
  return ads.computeVolts(raw) * 1000.0f;
}

// ── Welford online update ─────────────────────────────────────────────────────
static void welfordUpdate(double sample, uint32_t &n, double &mean, double &m2) {
  n++;
  double delta  = sample - mean;
  mean         += delta / (double)n;
  double delta2 = sample - mean;
  m2           += delta * delta2;
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);   // USB CDC settle on ESP32-S3

  pinMode(BOOT_PIN, INPUT_PULLUP);

  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  analogReadResolution(12);

  Wire.begin(SDA_PIN, SCL_PIN);
  if (!ads.begin()) {
    Serial.println(F("ERROR: ADS1115 not found. Check wiring (SDA=GPIO8, SCL=GPIO9, ADDR->GND)."));
    while (true) {}
  }
  ads.setGain(GAIN_FOUR);
  ads.setDataRate(RATE_ADS1115_860SPS);

  Serial.print(F("# Stage 2.1 | ESP32 GPIO"));
  Serial.print(ADC_PIN);
  Serial.print(F(" (internal ADC) vs ADS1115 A0 (I2C SDA=GPIO"));
  Serial.print(SDA_PIN);
  Serial.print(F(", SCL=GPIO"));
  Serial.print(SCL_PIN);
  Serial.println(F(")"));
  printHelp();
  Serial.println(F("time_ms,esp_mV,ads_mV,esp_baseline,ads_baseline,diff_mV"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();
  pollButton();

  uint32_t now    = millis();
  float    esp_mV = readEspMilliVolts();
  float    ads_mV = readAdsMilliVolts();

  // ── Calibration (Welford for both ADCs simultaneously) ───────────────────
  if (calibrating) {
    welfordUpdate((double)esp_mV, espCalCount, espCalMean, espCalM2);
    welfordUpdate((double)ads_mV, adsCalCount, adsCalMean, adsCalM2);

    espBaseline_mV = (float)espCalMean;   // live converging mean
    adsBaseline_mV = (float)adsCalMean;

    if (now - calStartMs >= CAL_WINDOW_MS) {
      calibrating  = false;
      espStddev_mV = (espCalCount > 1) ? sqrtf((float)(espCalM2 / (double)espCalCount)) : 0.0f;
      adsStddev_mV = (adsCalCount > 1) ? sqrtf((float)(adsCalM2 / (double)adsCalCount)) : 0.0f;
      calibrated   = true;

      Serial.print(F("# Calibration complete."));
      Serial.print(F("  n="));              Serial.print(espCalCount);
      Serial.print(F("  ESP: baseline="));   Serial.print(espBaseline_mV, 1);
      Serial.print(F(" mV  stddev="));       Serial.print(espStddev_mV, 2);
      Serial.print(F(" mV  ADS: baseline=")); Serial.print(adsBaseline_mV, 1);
      Serial.print(F(" mV  stddev="));        Serial.print(adsStddev_mV, 2);
      Serial.print(F(" mV  offset(ESP-ADS)="));
      Serial.print(espBaseline_mV - adsBaseline_mV, 2);
      Serial.println(F(" mV"));
    }
  }

  // ── CSV output ───────────────────────────────────────────────────────────
  float diff_mV = esp_mV - ads_mV;

  Serial.print(now);
  Serial.print(',');
  Serial.print(esp_mV, 1);
  Serial.print(',');
  Serial.print(ads_mV, 1);
  Serial.print(',');
  Serial.print(espBaseline_mV, 1);
  Serial.print(',');
  Serial.print(adsBaseline_mV, 1);
  Serial.print(',');
  Serial.println(diff_mV, 2);
}
