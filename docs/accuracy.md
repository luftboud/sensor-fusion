# Accuracy on the synthetic drive

`apps/report/accuracy.cpp` measures success criteria 2 and 3 of [the project](project.md) on the synthetic drive of [sim/synthetic_drive.h](../include/sensor_fusion/sim/synthetic_drive.h). The KITTI drive is for criterion 1 and is measured by [kitti_run](kitti-scenario.md).

- **Criterion 2:** the position RMSE of the filter over the whole route is at least 30% below the RMSE of the raw GNSS fixes. The drive has no outage.
- **Criterion 3:** after the GNSS outage, the error at reacquisition without the correction is at least 3 times the error with it.

## Method

Each seed gives two drives with the same noise. The only difference is the outage:

- **Without outage** (`outage_duration = 0`): the filter runs with every fix, and the IMU-only run gives the dead-reckoning baseline. Criterion 2 is read from this drive.
- **With outage** (default: 25 s to 40 s): the filter runs with the fixes that remain, and the IMU-only run is the same as above. Criterion 3 is read from this drive.

The synthetic generator draws the noise of every fix, also inside the outage, so a fix outside the outage is the same in both drives. The IMU data comes from its own noise stream and is the same too. The program checks that the IMU data and the reference match before it compares anything.

Every run starts exactly at the first reference sample, the IMU-only run too. The filter is told that this start is exact: `initial_position_std`, `initial_yaw_std` and `initial_speed_std` are 0, see [the start state](#the-start-state). The other parameters are the defaults of `EkfConfig`, which follow from the synthetic IMU, see [where the noise values come from](ekf-model.md#where-the-noise-values-come-from).

## Metrics

The numbers come from `ComputeFusionMetrics()` in [metrics.h](../include/sensor_fusion/ekf/metrics.h), the same functions as the KITTI report. See [metrics](metrics.md). The program only chooses the runs.

## Verdict

The seeds are `1..N`, with `N = 20` by default (`--seeds N`, 1 to 1000). For each criterion the program writes the value of every seed, the median, the minimum and the maximum. A criterion is met only when **every** seed meets it. That is stricter than the median and is deliberate: one bad seed should not hide behind a good average.

The targets are in [targets.h](../include/sensor_fusion/ekf/targets.h): `kCriterion2MinReduction = 0.3` and `kCriterion3MinRatio = 3.0`.

## Running

```bash
cmake --build build --target accuracy
build/accuracy --seeds 20
```

- Stdout stays empty.
- Stderr gets one verdict line per criterion and the path of the output.
- The output is `build/report/accuracy/accuracy.json` (`--out DIR` changes the directory).
- The exit status is 0 when the numbers were computed, whether or not the criteria are met. A criterion that is not met is in the verdict, not in the exit status.
- 1: an internal error or a write error; 2: bad arguments.

## Output

`accuracy.json` has these fields:

| Field | Meaning |
| --- | --- |
| `schema`, `producer`, `seeds` | version, producer name, number of seeds |
| `scenario` | outage start and duration, GNSS period and noise of the drive |
| `ekf` | the `EkfConfig` values used |
| `runs[]` | per seed: `criterion2` (raw GNSS RMSE, filter RMSE, reduction) and `criterion3` (time of reacquisition, filter error, IMU-only error, ratio) |
| `criteria` | per criterion: `target`, `median`, `min`, `max`, `seeds_met`, `verdict` |

A value that could not be computed is `null`. A `null` counts as not meeting the target.

## Result at the time of writing

Twenty seeds, 2026-12-20:

| Criterion | Target | Median | Min | Max | Seeds that meet it | Verdict |
| --- | --- | --- | --- | --- | --- | --- |
| 2: reduction below raw GNSS | 30% | 67.7% | 56.0% | 74.9% | 20 of 20 | met |
| 3: ratio at reacquisition | 3x | 7.23x | 3.59x | 22.26x | 20 of 20 | met |

Over 1000 seeds, criterion 2 is met by all 1000 and criterion 3 by 989, with a median of 7.66x and a minimum of 2.18x. So criterion 3 is met on the seeds 1 to 20, not on every possible seed.

The noise comes from the sensor and was not tuned to reach the targets. [NEES](ekf-model.md#consistency-of-the-covariance) checks it.

The known start alone is not enough. All rows use the same drives and the same known start:

| Filter | Criterion 2, median | Seeds | Criterion 3, median | Seeds |
| --- | --- | --- | --- | --- |
| 4 states, densities 0.3 and 0.03 | 40.5% | 20 of 20 | 2.23x | 4 of 20 |
| 4 states, densities of the sensor | -186.4% | 0 of 20 | 1.10x | 0 of 20 |
| 6 states, densities 0.3 and 0.03 | 40.3% | 19 of 20 | 2.21x | 2 of 20 |
| 6 states, densities of the sensor (now) | 67.7% | 20 of 20 | 7.23x | 20 of 20 |

The bias states and the densities of the sensor are needed together. Without bias states the sensor densities make the filter trust a biased IMU; with the old densities it barely learns the biases.

## The start state

Criterion 3 compares two runs that both start exactly at the reference. The IMU-only run keeps that exact start. With the default deviations of `EkfConfig` the filter would be told that its start is uncertain by 2 m, 0.2 rad and 1 m/s. It would spend the first fixes on a start error that is not there, and learn the biases later. So `accuracy` gives the filter the same knowledge the other run has.

This choice decides criterion 3:

| Start | Seeds | Criterion 2 | Criterion 3 | Criterion 3, median |
| --- | --- | --- | --- | --- |
| exact, declared known (as measured) | 20 | 20 met | 20 met | 7.23x |
| exact, declared uncertain | 20 | 20 met | 12 met | 3.49x |
| drawn from the prior for both runs, declared uncertain | 20 | 20 met | 19 met | 9.70x |
| exact, declared known (as measured) | 1000 | 1000 met | 989 met | 7.66x |
| exact, declared uncertain | 1000 | 994 met | 567 met | 3.26x |
| drawn from the prior for both runs, declared uncertain | 1000 | 982 met | 904 met | 9.18x |

In the third kind of run the filter and the IMU-only run share one wrong start. The filter corrects it and the IMU-only run cannot, so the ratio is large again.

The result therefore holds for a car whose position, heading and speed are known when the drive starts. A GNSS receiver alone does not give the heading of a parked car. With the start declared uncertain, the filter error at reacquisition is 6.4 m RMS over 1000 seeds, against 2.8 m with the known start. The IMU alone drifts by 17.9 m, so a ratio of 3 needs about 6 m.

## The bias prior

The initial bias deviations equal the size of the synthetic biases. A wider prior means less knowledge of the sensor. With the known start it hardly matters. Over 1000 seeds:

| Initial bias deviations | Criterion 2 | Criterion 3 | Criterion 3, median |
| --- | --- | --- | --- |
| default, 0.02 m/s² and 0.002 rad/s | 1000 met | 989 met | 7.66x |
| 2 times wider | 1000 met | 991 met | 7.68x |
| 5 times wider | 1000 met | 990 met | 7.64x |
| 10 times wider | 998 met | 987 met | 7.52x |

## Limits

- One drive shape: `DemoDrive()`, 65 s, with one outage. Other drives are not measured.
- One noise setting: the defaults of `SyntheticConfig`.
- The seeds vary the noise, not the drive.
- The start is known exactly, see [the start state](#the-start-state).
