---
name: Stage 4 comparator output
overview: Create stage4_comparator/stage4_comparator.ino, extending stage3 with a hysteresis comparator on the signal (adc_mV - baseline_mV) that drives a GPIO pin HIGH/LOW and adds a 5th Serial Plotter column for the comparator state.
todos:
  - id: stage4-sketch
    content: "Create stage4_comparator/stage4_comparator.ino: hysteresis comparator on signal_mV vs threshold_mV, GPIO2 digital output, 5-column serial output with comp_out, hyst serial command"
    status: completed
isProject: false
---

# Stage 4: Hysteresis Comparator

## What changes from stage3

- Compute `signal_mV = adc_mV - baseline_mV` each loop iteration.
- Compare `signal_mV` against two thresholds derived from the calibrated `threshold_mV`:
  - **High threshold** (turn ON): `signal_mV > threshold_mV`
  - **Low threshold** (turn OFF): `signal_mV < threshold_mV * hyst_factor`
- Drive a digital output pin **HIGH** when ON, **LOW** when OFF.
- Add two serial output columns, making 5 total:

```
time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out
```

  - `signal_mV` — `adc_mV - baseline_mV` (the zero-referenced signal)
  - `comp_out` — scaled to a plottable range (0 or same scale as threshold, e.g. 0 / threshold_mV) so it overlays cleanly

- New serial command: `hyst <0.0-1.0>` to tune the hysteresis factor (default **0.5**).

## Signal and comparator logic

```
signal_mV = adc_mV - baseline_mV

if (!comp_state && signal_mV > threshold_mV)   --> comp_state = true   (rising edge)
if ( comp_state && signal_mV < threshold_mV * hyst_factor) --> comp_state = false (falling edge)

digitalWrite(OUT_PIN, comp_state ? HIGH : LOW)
```

When `baseline_mV = 0` (uncalibrated), the comparator stays LOW regardless -- guarded by a `calibrated` flag set at end of first calibration.

## Output pin

GPIO **2** (safe ADC1-free pin on ESP32-S3, easily changed via `OUT_PIN` constant).

## Plotter columns

`comp_out` is printed as `threshold_mV` when HIGH and `0` when LOW so the step appears at the same vertical level as the threshold line, making the crossing visually obvious without a separate axis.

## Serial commands (all stage3 commands carried forward, add one)

| Command | Effect |
|---|---|
| `atten <0\|2\|6\|11>` | ADC attenuation |
| `factor <x>` | Threshold multiplier; recalc threshold = x * stddev |
| `hyst <x>` | Hysteresis factor 0..1 (default 0.5); recalc low threshold = threshold * x |
| `? or h` | Help, shows current factor, hyst, stddev, threshold |

## State variables added vs stage3

- `static const uint8_t OUT_PIN = 2`
- `static bool comp_state = false` — current comparator output
- `static bool calibrated = false` — guard: keep comp LOW until first calibration done
- `static float hyst_factor = 0.5f`

## New file

[stage4_comparator/stage4_comparator.ino](stage4_comparator/stage4_comparator.ino) — new sketch, stage3 unchanged.

## Signal flow

```mermaid
flowchart LR
    ADC["analogReadMilliVolts(GPIO4)"] --> Diff["signal_mV = adc_mV - baseline_mV"]
    Diff --> Hyst{"comp_state?"}
    Hyst -->|"false: signal > threshold"| TurnOn["comp_state = true"]
    Hyst -->|"true: signal < threshold*hyst"| TurnOff["comp_state = false"]
    Hyst -->|"no change"| Hold["hold state"]
    TurnOn --> GPIO["digitalWrite(OUT_PIN, HIGH)"]
    TurnOff --> GPIO2["digitalWrite(OUT_PIN, LOW)"]
    GPIO --> Plot["Serial: ...signal_mV, comp_out"]
    GPIO2 --> Plot
    Hold --> GPIO3["digitalWrite unchanged"]
    GPIO3 --> Plot
```
