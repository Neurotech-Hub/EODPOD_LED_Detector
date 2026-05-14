---
name: Stage 3 threshold stddev
overview: Create stage3_threshold/stage3_threshold.ino, extending stage2 with online std dev computation (Welford's algorithm) during the 5-second calibration window, a tunable threshold factor, and threshold_mV added as a 4th Serial Plotter trace.
todos:
  - id: stage3-sketch
    content: "Create stage3_threshold/stage3_threshold.ino: Welford stddev during 5s calibration, threshold_mV = factor*stddev, 4-column serial output, serial factor command"
    status: completed
isProject: false
---

# Stage 3: Std Dev Threshold

## What changes from stage2

- During the 5-second BOOT-button calibration window, compute **mean and std dev simultaneously** using Welford's one-pass online algorithm (no sample buffer).
- After calibration, lock in `baseline_mV`, `stddev_mV`, and derive:

```
threshold_mV = baseline + factor * stddev_mV
```

- `factor` defaults to **1.5**, tunable via a new serial command `factor <value>` (recalculates threshold instantly from the stored stddev).
- Serial Plotter output gains a 4th column:

```
time_ms,adc_mV,baseline_mV,threshold_mV
```

- No digital output pin yet (stage 4).

## Welford's algorithm (online, constant memory)

Runs inside the calibration block each loop iteration alongside the existing accumulator:

```cpp
// Welford's online mean + variance
calCount++;
double delta  = adc_mV - calMean;
calMean      += delta / calCount;
double delta2 = adc_mV - calMean;
calM2        += delta * delta2;
// stddev = sqrt(calM2 / calCount)  -- computed once at window end
```

Variables needed: `double calMean`, `double calM2`, `uint32_t calCount` (replaces the old `uint64_t calSum`).

## New/changed state variables vs stage2

- Remove: `uint64_t calSum` (mean now tracked via `calMean`)
- Add: `double calMean`, `double calM2`
- Add: `float stddev_mV`, `float threshold_mV`, `float factor = 1.5f`

During calibration, the running average (`calMean`) is still shown as the live `baseline_mV` trace so convergence is visible.

## Serial commands (carry all from stage2, add one)


| Command          | Effect                                                                                             |
| ---------------- | -------------------------------------------------------------------------------------------------- |
| `atten <0        | 2                                                                                                  |
| `factor <value>` | Set threshold multiplier; recalculate `threshold_mV = baseline_mV + value * stddev_mV` immediately |
| `? or h`         | Print help including factor and current std dev                                                    |


## Signal flow

```mermaid
flowchart LR
    OPT101["OPT101 Output"] --> ADC["analogReadMilliVolts(GPIO4)"]
    ADC --> Plot["Serial: adc_mV"]
    ADC --> CalBlock{"Calibrating?"}
    CalBlock -->|Yes| Welford["Welford update calMean, calM2"]
    CalBlock -->|No| Hold["Hold baseline, stddev, threshold"]
    Welford -->|"5s elapsed"| Finalize["baseline=calMean, stddev=sqrt(M2/N), threshold=baseline+factor*stddev"]
    Finalize --> Hold
    Hold --> Plot
    Plot --> SerialOut["Serial: time_ms, adc_mV, baseline_mV, threshold_mV"]
    BOOT["BOOT button"] -->|"falling edge"| CalBlock
    FactorCmd["Serial: factor X"] --> Recalc["threshold = baseline + X * stddev"]
```



## New file

[stage3_threshold/stage3_threshold.ino](stage3_threshold/stage3_threshold.ino) -- new sketch, stage2 is unchanged.