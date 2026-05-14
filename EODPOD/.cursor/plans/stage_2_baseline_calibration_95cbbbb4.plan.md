---
name: Stage 2 baseline calibration
overview: Create a new stage2_baseline sketch that extends stage1_esp32 with BOOT-button-triggered 5-second baseline averaging, outputting time_ms, adc_mV, and baseline_mV for the Serial Plotter.
todos:
  - id: stage2-sketch
    content: "Create stage2_baseline/stage2_baseline.ino: BOOT button baseline calibration with 5s averaging window, serial output time_ms,adc_mV,baseline_mV"
    status: completed
isProject: false
---

# Stage 2: Button-Triggered Baseline Calibration

## Behavior

1. On boot, `baseline_mV` starts at **0** (uncalibrated). The plotter shows a flat 0 baseline against the live sensor trace, making it obvious calibration hasn't happened yet.
2. User presses the **BOOT button (GPIO0, active LOW)** at any time.
3. The sketch enters a **5-second calibration window**: it accumulates every `analogReadMilliVolts()` sample taken during those 5 seconds and computes the average.
4. After 5 seconds, `baseline_mV` is set to that average and held constant until the next button press.
5. Pressing BOOT again restarts the 5-second window (re-calibrates for new lighting).

During calibration, a `#` status line is printed once at start and once at end so the user sees it in Serial Monitor without disrupting the plotter traces.

## Serial output (3 columns, Serial Plotter compatible)

```
time_ms,adc_mV,baseline_mV
```

Both `adc_mV` and `baseline_mV` appear as separate traces. During calibration, `baseline_mV` ramps toward its final value (live running average shown each sample) so the plotter shows convergence visually.

## Signal flow

```mermaid
flowchart LR
    OPT101["OPT101 Output"] --> ADC["analogReadMilliVolts(GPIO4)"]
    ADC --> Serial["Serial print adc_mV"]
    ADC --> CalcBaseline{"Calibrating?"}
    CalcBaseline -->|Yes| Accumulate["Sum samples, increment count"]
    CalcBaseline -->|No| Hold["Hold baseline_mV"]
    Accumulate --> ShowRunning["baseline_mV = runningAvg"]
    Hold --> Serial2["Serial print baseline_mV"]
    ShowRunning --> Serial2
    BOOT["BOOT btn press"] -->|"Starts 5s window"| CalcBaseline
```

## New file

[stage2_baseline/stage2_baseline.ino](stage2_baseline/stage2_baseline.ino) -- new sketch, does not modify stage1.

## Implementation details

- **Button handling**: GPIO0 configured as `INPUT_PULLUP`. Debounced with a simple 50 ms guard (ignore presses within 50 ms of the last edge). On falling edge, set `calibrating = true`, record `calStartMs = millis()`, zero the accumulator and count.
- **Calibration accumulator**: `uint64_t calSum` and `uint32_t calCount`. Each loop iteration during calibration adds the current `analogReadMilliVolts()` reading. After 5000 ms elapsed, `baseline_mV = calSum / calCount` and `calibrating` is cleared.
- **Baseline display during calibration**: Print `calSum / calCount` (running average) as the baseline column so the plotter shows it converging, not jumping from 0 to final.
- **Attenuation serial commands**: Carry over from stage1 unchanged (the `atten` / `?` / `h` commands).
- **No extra libraries required**.
- **Memory**: Only a few extra integers -- well within ESP32 SRAM.
