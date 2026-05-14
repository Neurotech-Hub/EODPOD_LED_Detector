---
name: Stage 5 ADS1115 comparator
overview: Create a new stage 5 sketch that uses only the ADS1115 (external ADC via I2C) as the primary input, combined with the Welford baseline calibration, std-dev threshold, and hysteresis comparator + GPIO output from stages 3-4.
todos:
  - id: create-stage5
    content: Create `stage5_ads_comparator/stage5_ads_comparator.ino` -- ADS1115-only input with Welford calibration, threshold, and hysteresis comparator on GPIO2
    status: in_progress
isProject: false
---

# Stage 5: ADS1115 Threshold Comparator

## Goal

New sketch `stage5_ads_comparator/stage5_ads_comparator.ino` that merges:

- **ADS1115 I2C input** from [stage2.1_adc_compare.ino](stage2.1_adc_compare/stage2.1_adc_compare.ino) (gain, rate, `readAdsMilliVolts()`, `Wire.begin(8,9)`)
- **Welford calibration + threshold** from [stage3_threshold.ino](stage3_threshold/stage3_threshold.ino) (single Welford accumulator, `factor`, `threshold_mV = factor * stddev_mV`)
- **Hysteresis comparator + GPIO2 output** from [stage4_comparator.ino](stage4_comparator/stage4_comparator.ino) (`signal_mV = adc_mV - baseline_mV`, turn-on/turn-off with `hyst_factor`, `calibrated` guard, `OUT_PIN = GPIO2`)

All ESP32 internal ADC code is removed: no `ADC_PIN`, no `analogReadMilliVolts()`, no `analogSetPinAttenuation()`, no `atten` command, no `avg` command, no `readEspMilliVolts()`.

## What stays from stage 2.1

- `Wire.begin(SDA_PIN=8, SCL_PIN=9)` and `Adafruit_ADS1115 ads`
- `readAdsMilliVolts()` -- single-shot `ads.readADC_SingleEnded(0)`, clamp negative, `computeVolts() * 1000`
- Serial commands: `gain <0..5>`, `rate <0..7>`
- Label helpers: `gainLabel()`, `rateLabel()`

## What comes from stages 3-4

- Single Welford accumulator (`calCount`, `calMean`, `calM2`) fed with ADS1115 readings
- Locked results: `baseline_mV`, `stddev_mV`, `threshold_mV`, `factor` (default 2)
- Hysteresis comparator: `comp_state`, `hyst_factor` (default 0.5), `calibrated` guard
- `OUT_PIN = GPIO2` digital output (HIGH when comp ON, LOW when OFF)
- Re-calibration disarms comparator and forces `OUT_PIN` LOW
- Serial commands: `factor <x>`, `hyst <x>`

## What is removed (internal ADC)

- `ADC_PIN`, `currentAtten`, `adcAvgSamples`, `attenLabel()`, `applyAtten()`, `applyAvgSamples()`
- `analogSetPinAttenuation()`, `analogReadResolution()`, `analogReadMilliVolts()`
- `readEspMilliVolts()`, dual Welford accumulators, `espCal`* / `espBaseline_mV` / `espStddev_mV`
- `atten` and `avg` serial commands

## Signal chain

```mermaid
flowchart TD
    OPT101["OPT101 OUT"] --> ADS_A0["ADS1115 A0"]
    ADS_A0 -->|"I2C (GPIO8/9)"| ESP32["ESP32-S3-Zero"]
    BOOT["BOOT Button (GPIO0)"] --> ESP32
    ESP32 -->|"GPIO2"| OUT["Comparator Output"]
    ESP32 --> Serial["USB Serial CSV"]
```



## CSV output

`time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out`

Same 6-column format as [stage4_comparator.ino](stage4_comparator/stage4_comparator.ino), but `adc_mV` now comes from the ADS1115.

## Serial commands

- `gain <0..5>` -- ADS1115 PGA
- `rate <0..7>` -- ADS1115 data rate
- `factor <x>` -- threshold multiplier (recalculates `threshold_mV`)
- `hyst <x>` -- hysteresis factor 0..1
- `? / h` -- help with current ADS1115 settings, calibration stats, and comparator state

