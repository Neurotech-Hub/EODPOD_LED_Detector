/*
 * Stage 6: MCP33151 Threshold Comparator
 * Board: Adafruit ItsyBitsy 32u4 5V (ATmega32u4, 16 MHz)
 *
 * Signal chain: OPT101 OUT --> MCP33151 AIN+ (SPI)
 *
 * Ports the Welford baseline calibration, std-dev threshold, and hysteresis
 * comparator from stage5 onto the MCP33151 14-bit SAR ADC.  The ADS1115 I2C
 * path is replaced by the MCP33151 SPI path from the unit test.
 *
 *   threshold_mV = factor * stddev_mV  (locked at calibration; signal centred)
 *
 *   signal_mV = adc_mV - baseline_mV
 *   Turn ON  (comp HIGH): signal_mV >  threshold_mV
 *   Turn OFF (comp LOW):  signal_mV <  threshold_mV * hyst_factor
 *
 * Calibration (CAL button, pin 5, active LOW):
 *   Press the onboard button to start a 5-second baseline window.
 *   Pin 5 is INPUT_PULLUP: idle HIGH, pressed LOW (SWITCH net to GNDA).
 *   Press again to re-calibrate; comparator is disarmed during the window.
 *   Type "cal" in the Serial Monitor to re-calibrate without the button.
 *
 * Digital output: pin 12 (SIG_PIN)    -- HIGH when signal exceeds threshold.
 *                 pin 9  (THRESH_PIN) -- HIGH when comparator is armed (calibrated).
 *
 * Onboard LED (pin 13, red):
 *   Startup  -- short blink pattern, then off until the first calibration.
 *   Baseline -- blinks for the 5-second calibration window.
 *   Running  -- steady ON once the baseline is locked (device is working).
 *   Recal    -- blinks again for the new window, then returns to steady ON.
 *   Command  -- two short winks when factor, hyst, rate, or help is accepted.
 *              A rejected value does not wink. "cal" uses the baseline blink.
 *
 * MCP33151 wiring (U3, from schematic):
 *   CNVST/CS  (pin 6)  --> ItsyBitsy pin 11 (CS)
 *   SCLK      (pin 8)  --> SCK
 *   SDO       (pin 7)  --> MISO
 *   SDI       (pin 9)  --> DVIO (no BUSY mode, tie HIGH)
 *   VREF      (pin 1)  --> LT1790-2.048 (2.048 V precision reference)
 *   AVDD      (pin 2)  --> 1.8 V supply rail
 *   AIN+      (pin 3)  --> OPT101 OUT
 *   AIN-      (pin 4)  --> GNDA
 *   GND       (pin 5)  --> GNDA
 *   DVIO      (pin 10) --> +5VA
 *
 * MCP33151 SPI protocol (3-wire CS mode, no BUSY, SPI Mode 0):
 *   1. CS HIGH  → rising edge starts conversion
 *   2. Wait >= tCNV (1400 ns max for -05 variant)
 *   3. CS LOW   → MSB appears on SDO
 *   4. Clock out 16 bits (14 data + 2 don't-care)
 *   5. CS HIGH  → back to acquisition / standby
 *   Raw 14-bit code = (SPI_word >> 2) & 0x3FFF
 *
 * Serial output (115200 baud, Arduino Serial Plotter compatible):
 *   time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out,sample_us
 *
 *   comp_out is printed as threshold_mV when HIGH, 0 when LOW.
 *
 * Serial commands (Serial Monitor, line ending LF or NL):
 *   factor <x>   threshold multiplier x>=0 (default 5.0); threshold = x * stddev
 *   hyst   <x>   hysteresis factor 0..1 (default 0.5)
 *   rate   <ms>  sample/print interval in ms (default 1)
 *   cal          re-run 5-second calibration (blocks loop)
 *   ? or h       print help
 *   Lines starting with "#" are status/ack -- safe to ignore in Serial Plotter.
 *
 * Required library: (none beyond Arduino core + SPI)
 * Board package:    arduino:avr (Arduino Board Manager)
 * Board target:     Adafruit ItsyBitsy 32u4 5V
 */

#include <Arduino.h>
#include <SPI.h>
#include <math.h>

// ── Pins ──────────────────────────────────────────────────────────────────────
static const uint8_t ADC_CS_PIN  = 11;   // MCP33151 CNVST/CS
static const uint8_t SIG_PIN     = 12;   // HIGH when signal exceeds threshold
static const uint8_t THRESH_PIN  =  9;   // HIGH when comparator is armed (calibrated)
static const uint8_t CAL_BTN_PIN =  5;   // CAL button (SWITCH net, active LOW)
static const uint8_t LED_PIN     = 13;   // ItsyBitsy 32u4 onboard red LED (active HIGH)

// ── MCP33151 constants ───────────────────────────────────────────────────────
static const float    VREF_V      = 2.048f;
static const uint8_t  ADC_BITS    = 14;
static const float    MV_PER_LSB  = (VREF_V / (float)(1U << ADC_BITS)) * 1000.0f;

// ── SPI settings ──────────────────────────────────────────────────────────────
// ATmega32u4 @ 16 MHz: F_CPU/2 = 8 MHz (MCP33151 supports up to 100 MHz)
static const SPISettings adcSPI(8000000, MSBFIRST, SPI_MODE0);

// ── Calibration parameters ────────────────────────────────────────────────────
static const uint32_t CAL_WINDOW_MS = 5000;
static const uint32_t DEBOUNCE_MS   = 50;
static const uint32_t CAL_BLINK_MS  = 120;   // onboard LED half-period during baseline
static const uint32_t ACK_HALF_MS   = 60;    // each half of a command-ack wink
static const uint8_t  ACK_BLINKS    = 2;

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
static float factor       = 5.0f;
static float threshold_mV = 0.0f;

// ── Comparator state ──────────────────────────────────────────────────────────
static bool  comp_state  = false;
static float hyst_factor = 0.5f;

// ── Sample pacing ─────────────────────────────────────────────────────────────
static uint32_t printInterMs = 1;
static uint32_t lastPrintMs  = 0;

// ── Button state ──────────────────────────────────────────────────────────────
static bool     lastBtnState   = HIGH;
static uint32_t lastDebounceMs = 0;

// ── Onboard LED ───────────────────────────────────────────────────────────────
static bool     ledOn          = false;
static uint32_t ledToggleMs    = 0;
static uint8_t  ackTogglesLeft = 0;   // non-zero while a command ack is playing
static uint32_t ackToggleMs    = 0;

// ── Serial command buffer ─────────────────────────────────────────────────────
static char    cmdBuf[32];
static uint8_t cmdLen = 0;

// ── Forward declarations ──────────────────────────────────────────────────────
static uint16_t readMCP33151Raw();
static float    rawToMillivolts(uint16_t code);
static void     startCalibration();
static void     pollButton();
static void     printHelp();
static void     pollSerial();
static void     startupLedDance();
static void     ackCommand();
static void     updateStatusLed(uint32_t now);

// ── MCP33151 single-shot read ─────────────────────────────────────────────────
static uint16_t readMCP33151Raw() {
  SPI.beginTransaction(adcSPI);

  // Rising edge on CS starts conversion
  digitalWrite(ADC_CS_PIN, HIGH);

  // Wait for conversion -- tCNV max = 1400 ns (-05); 2 us satisfies all variants
  delayMicroseconds(2);

  // CS LOW -- SDO exits Hi-Z, MSB appears
  digitalWrite(ADC_CS_PIN, LOW);

  // Clock out 16 bits (14 data + 2 trailing don't-care)
  uint16_t raw = SPI.transfer16(0x0000);

  // CS HIGH -- back to acquisition / standby
  digitalWrite(ADC_CS_PIN, HIGH);

  SPI.endTransaction();

  return (raw >> 2) & 0x3FFF;
}

static float rawToMillivolts(uint16_t code) {
  return (float)code * MV_PER_LSB;
}

// ── Start 5-second Welford calibration window ─────────────────────────────────
static void startCalibration() {
  calibrating = true;
  calibrated  = false;
  comp_state  = false;
  digitalWrite(SIG_PIN,    LOW);
  digitalWrite(THRESH_PIN, LOW);   // disarmed during calibration

  calStartMs  = millis();
  calCount    = 0;
  calMean     = 0.0;
  calM2       = 0.0;
  baseline_mV = 0.0f;

  ledOn       = true;
  ledToggleMs = millis();
  digitalWrite(LED_PIN, HIGH);

  // Serial.println(F("# Calibration started - hold still for 5 seconds..."));
}

// ── Onboard LED: boot dance, blink while baseline is taken, solid when armed ─
static void startupLedDance() {
  // Quick-quick-quick, a pause, then one longer pulse. Ends off.
  static const uint16_t stepsMs[] = {50, 50, 50, 50, 50, 180, 280, 80};
  for (uint8_t i = 0; i < sizeof(stepsMs) / sizeof(stepsMs[0]); i++) {
    bool on = (i % 2) == 0;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
    delay(stepsMs[i]);
  }
  ledOn = false;
  digitalWrite(LED_PIN, LOW);
}

// Two short winks. Inverts the current LED so it shows against solid ON or OFF.
// Does not block; updateStatusLed() finishes the pattern between ADC samples.
static void ackCommand() {
  ackTogglesLeft = ACK_BLINKS * 2;
  ackToggleMs    = millis();
  digitalWrite(LED_PIN, ledOn ? LOW : HIGH);
}

static void updateStatusLed(uint32_t now) {
  if (ackTogglesLeft > 0) {
    if (now - ackToggleMs < ACK_HALF_MS) return;
    ackToggleMs = now;
    ackTogglesLeft--;
    // Odd counts are the gaps (status level). Even counts are the winks.
    // Count 0 is the end: leave the LED on its status level.
    bool on = (ackTogglesLeft == 0 || (ackTogglesLeft & 1)) ? ledOn : !ledOn;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
    return;
  }

  if (calibrating) {
    if (now - ledToggleMs >= CAL_BLINK_MS) {
      ledToggleMs = now;
      ledOn = !ledOn;
      digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
    }
    return;
  }

  if (calibrated) {
    if (!ledOn) {
      ledOn = true;
      digitalWrite(LED_PIN, HIGH);
    }
    return;
  }

  if (ledOn) {
    ledOn = false;
    digitalWrite(LED_PIN, LOW);
  }
}

// ── Button poll: falling-edge detect with debounce ────────────────────────────
static void pollButton() {
  bool state = digitalRead(CAL_BTN_PIN);
  uint32_t now = millis();

  if (state == lastBtnState) return;

  if (now - lastDebounceMs < DEBOUNCE_MS) {
    lastBtnState = state;
    return;
  }
  lastDebounceMs = now;
  lastBtnState   = state;

  if (state == LOW) {
    startCalibration();
  }
}

// ── Help ──────────────────────────────────────────────────────────────────────
static void printHelp() {
  // Serial.println(F("# --- MCP33151 Comparator ---"));
  // Serial.print(  F("#  VREF    : ")); Serial.print(VREF_V, 3);   Serial.println(F(" V (LT1790-2.048)"));
  // Serial.print(  F("#  LSB     : ")); Serial.print(MV_PER_LSB, 4); Serial.println(F(" mV"));
  // Serial.print(  F("#  Range   : 0 .. ")); Serial.print(VREF_V * 1000.0f, 1); Serial.println(F(" mV"));
  // Serial.println(F("# --- Commands ---"));
  // Serial.println(F("#  factor <x>  threshold = x * stddev (x>=0, default 2.0)"));
  // Serial.println(F("#  hyst   <x>  comp OFF when signal < threshold * x (default 0.5)"));
  // Serial.println(F("#  rate   <ms> sample/print interval in ms (default 1)"));
  // Serial.println(F("#  cal         re-run 5-second calibration"));
  // Serial.println(F("#  ? or h      this help"));
  // Serial.println(F("# Press CAL button (pin 5) to start 5-second baseline calibration."));
  // Serial.println(F("# --- Current settings ---"));
  // Serial.print(F("#  factor      = ")); Serial.println(factor, 3);
  // Serial.print(F("#  hyst_factor = ")); Serial.println(hyst_factor, 3);
  // Serial.print(F("#  rate        = ")); Serial.print(printInterMs); Serial.println(F(" ms"));
  if (calibrated) {
    // Serial.print(F("#  baseline_mV  = ")); Serial.print(baseline_mV,  2); Serial.println(F(" mV"));
    // Serial.print(F("#  stddev_mV    = ")); Serial.print(stddev_mV,    2); Serial.println(F(" mV"));
    // Serial.print(F("#  threshold_mV = ")); Serial.print(threshold_mV, 2); Serial.println(F(" mV"));
  } else {
    // Serial.println(F("#  Not calibrated. Press CAL button or type 'cal'."));
  }
}

// ── Serial command handler ────────────────────────────────────────────────────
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

      if (*p == '?' || *p == 'h' || *p == 'H') { printHelp(); ackCommand(); continue; }

      if (strncasecmp(p, "factor", 6) == 0 && (p[6] == ' ' || p[6] == '\t')) {
        float f = atof(p + 7);
        if (f >= 0.0f) {
          factor       = f;
          threshold_mV = factor * stddev_mV;
          ackCommand();
          // Serial.print(F("# factor set: "));     Serial.println(factor, 3);
          // Serial.print(F("# threshold_mV = "));  Serial.println(threshold_mV, 2);
        } else {
          // Serial.println(F("# factor must be >= 0"));
        }
        continue;
      }
      if (strncasecmp(p, "hyst", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        float h = atof(p + 5);
        if (h >= 0.0f && h <= 1.0f) {
          hyst_factor = h;
          ackCommand();
          // Serial.print(F("# hyst_factor set: ")); Serial.println(hyst_factor, 3);
          // Serial.print(F("# comp OFF below: "));  Serial.print(threshold_mV * hyst_factor, 2);
          // Serial.println(F(" mV (signal)"));
        } else {
          // Serial.println(F("# hyst must be between 0.0 and 1.0"));
        }
        continue;
      }
      if (strncasecmp(p, "rate", 4) == 0 && (p[4] == ' ' || p[4] == '\t')) {
        uint32_t r = (uint32_t)atol(p + 5);
        if (r == 0) r = 1;
        printInterMs = r;
        ackCommand();
        // Serial.print(F("# rate set: ")); Serial.print(printInterMs); Serial.println(F(" ms"));
        continue;
      }
      if (strncasecmp(p, "cal", 3) == 0 && (p[3] == '\0' || p[3] == '\r')) {
        startCalibration();
        continue;
      }

      // Serial.println(F("# unknown command - type ? for help"));
      continue;
    }
    if (cmdLen < sizeof(cmdBuf) - 1)
      cmdBuf[cmdLen++] = c;
    else
      cmdLen = 0;
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  startupLedDance();   // visible immediately, before the USB serial wait

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}   // wait for USB CDC (up to 3 s)

  pinMode(ADC_CS_PIN,  OUTPUT);
  digitalWrite(ADC_CS_PIN, HIGH);          // idle: CS HIGH = acquisition

  pinMode(CAL_BTN_PIN, INPUT_PULLUP);   // idle HIGH; pressed pulls SWITCH to GNDA
  pinMode(SIG_PIN,     OUTPUT);
  pinMode(THRESH_PIN,  OUTPUT);
  digitalWrite(SIG_PIN,    LOW);
  digitalWrite(THRESH_PIN, LOW);

  SPI.begin();

  // MCP33151 auto-calibrates ~450 ms after power-up; give it time.
  delay(500);

  // Discard initial readings to let the ADC settle.
  for (int i = 0; i < 10; i++) {
    readMCP33151Raw();
    delayMicroseconds(10);
  }

  // Serial.println();
  // Serial.println(F("# Stage 6 | MCP33151 14-bit SAR ADC (SPI) | ItsyBitsy 32u4 5V"));
  // Serial.print(  F("# CS=pin ")); Serial.print(ADC_CS_PIN);
  // Serial.print(  F("  SIG=pin ")); Serial.print(SIG_PIN);
  // Serial.print(  F("  THRESH=pin ")); Serial.print(THRESH_PIN);
  // Serial.print(  F("  CAL=pin ")); Serial.println(CAL_BTN_PIN);

  printHelp();
  // Serial.println(F("time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out,sample_us"));
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  pollSerial();
  pollButton();

  uint32_t now       = millis();
  uint32_t t0        = micros();
  uint16_t code      = readMCP33151Raw();
  uint32_t sample_us = micros() - t0;
  float    adc_mV    = rawToMillivolts(code);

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
      ledOn        = true;
      digitalWrite(LED_PIN, HIGH);   // solid: baseline locked, device is working

      // Serial.print(F("# Calibration complete."));
      // Serial.print(F("  n="));            Serial.print(calCount);
      // Serial.print(F("  baseline="));     Serial.print(baseline_mV, 1);
      // Serial.print(F(" mV  stddev="));    Serial.print(stddev_mV, 2);
      // Serial.print(F(" mV  threshold="));  Serial.print(threshold_mV, 2);
      // Serial.println(F(" mV  -- comparator armed."));

      digitalWrite(THRESH_PIN, HIGH);   // threshold is now set and active
    }
  }

  float signal_mV = adc_mV - baseline_mV;

  // ── Hysteresis comparator (only active after calibration) ─────────────────
  if (calibrated) {
    if (!comp_state && signal_mV > threshold_mV) {
      comp_state = true;
      digitalWrite(SIG_PIN, HIGH);
    } else if (comp_state && signal_mV < threshold_mV * hyst_factor) {
      comp_state = false;
      digitalWrite(SIG_PIN, LOW);
    }
  }

  float comp_out = comp_state ? threshold_mV : 0.0f;

  updateStatusLed(now);

  if (now - lastPrintMs < printInterMs) return;
  lastPrintMs = now;

  // ── CSV: time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out,sample_us
  // Serial.print(now);
  // Serial.print(',');
  // Serial.print(adc_mV, 1);
  // Serial.print(',');
  // Serial.print(baseline_mV, 2);
  // Serial.print(',');
  // Serial.print(threshold_mV, 2);
  // Serial.print(',');
  // Serial.print(signal_mV, 1);
  // Serial.print(',');
  // Serial.print(comp_out, 0);
  // Serial.print(',');
  // Serial.println(sample_us);
}
