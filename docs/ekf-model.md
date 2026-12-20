# EKF model

The 2D extended Kalman filter fuses GNSS position with the IMU's forward acceleration and yaw rate. This page states the model once. Both implementations, the static `PlanarEkf` and the dynamic `PlanarEkfDynamic`, run this model. The types of the state and the scenario are in [2D scenario types](ekf-scenario.md). The Ukrainian version is [docs/ua/ekf-model.md](ua/ekf-model.md), and its formulas match this page.

## State

The state is a column vector with six entries, in this order:

```text
x = [east, north, yaw, v, b_a, b_w]^T
```

`east` and `north` are metres from the drive origin. `yaw` is the heading in radians, with 0 pointing east and positive counter-clockwise. `v` is the signed forward speed in m/s. The position rates are `v cos(yaw)` and `v sin(yaw)`. The first four entries are `State2d` in `state.h`.

`b_a` (m/s²) and `b_w` (rad/s) are the constant offsets of the accelerometer and the gyroscope. The filter estimates them and subtracts them from every IMU sample. They belong to the sensor, not to the car, so they are not in `State2d`: `EkfEstimate` reports them as `accel_bias` and `gyro_bias`.

The covariance is `P`, a 6×6 symmetric matrix. The filter stores a square-root factor `L` with `P = L L^T`, so `P` is never formed explicitly. The matrix `L` is the one the code keeps.

## Inputs and noise

One IMU sample `(ax, wz)` is held over `[t_k, t_{k+1})`, and the step length is `dt = t_{k+1} - t_k`:

- `ax` is the forward specific force in body x (m/s²).
- `wz` is the yaw rate about body z (rad/s). Positive turns left.

Two process noise densities, `sigma_a` (`accel_noise_density`) and `sigma_w` (`gyro_noise_density`), give the increment noise over one step. Two more, `s_a` (`accel_bias_walk`) and `s_w` (`gyro_bias_walk`), let the biases drift as a random walk:

```text
speed increment noise:  dv ~ N(0, sigma_a^2 dt)
yaw increment noise:    dpsi ~ N(0, sigma_w^2 dt)
bias increments:        db_a ~ N(0, s_a^2 dt),   db_w ~ N(0, s_w^2 dt)
Q = diag(sigma_a^2 dt, sigma_w^2 dt, s_a^2 dt, s_w^2 dt)
```

### Where the noise values come from

The densities follow from the IMU and are not tuned to the targets. A sensor with white noise of standard deviation `sigma` per sample, one sample every `dt`, adds `sigma dt` of error to the increment of one step. Setting that equal to `density sqrt(dt)` gives

```text
density = sigma sqrt(dt)
```

The defaults of `EkfConfig` describe the IMU of [`SyntheticConfig`](synthetic-drive.md) at 100 Hz. A test checks that the two agree.

| Parameter | Value | From |
| --- | --- | --- |
| `accel_noise_density` | 0.005 (m/s²)/√Hz | 0.05 m/s² per sample × √0.01 s |
| `gyro_noise_density` | 0.0005 (rad/s)/√Hz | 0.005 rad/s per sample × √0.01 s |
| `initial_accel_bias_std` | 0.02 m/s² | the size of the accelerometer bias |
| `initial_gyro_bias_std` | 0.002 rad/s | the size of the gyroscope bias |
| `accel_bias_walk` | 2e-4 (m/s²)/√s | a tenth of the bias in 100 s |
| `gyro_bias_walk` | 2e-5 (rad/s)/√s | a tenth of the bias in 100 s |

The synthetic bias is constant, so its true random walk is zero. The small values keep the filter from becoming certain of a bias that a real sensor changes. Making them 10 times smaller or 5 times larger moves the medians of `accuracy` by at most 1.9 percentage points and 0.30x over 20 seeds, and the same number of seeds meets both criteria. Another IMU needs its own values.

A GNSS fix gives east and north with independent noise of standard deviation `sigma_g` (`gnss_position_std`):

```text
z = [east_fix, north_fix]^T,   R = sigma_g^2 I_2
```

The prior is diagonal, with `sigma_p` (`initial_position_std`) for east and north, `sigma_psi` (`initial_yaw_std`) for yaw, `sigma_v` (`initial_speed_std`) for speed, and `sigma_ba` (`initial_accel_bias_std`) and `sigma_bw` (`initial_gyro_bias_std`) for the biases:

```text
P0 = diag(sigma_p^2, sigma_p^2, sigma_psi^2, sigma_v^2, sigma_ba^2, sigma_bw^2)
```

## Prediction

Let `a = ax - b_a` and `w = wz - b_w` be the corrected sample, `psi_m = yaw + w dt / 2` the midpoint heading, and `d = (v + a dt / 2) dt` the distance over the step. The nonlinear step is:

```text
east'  = east + d cos(psi_m)
north' = north + d sin(psi_m)
yaw'   = yaw + w dt
v'     = v + a dt
b_a'   = b_a
b_w'   = b_w
```

The Jacobian `F = df/dx` is the identity, except for these ten entries:

```text
F[east, yaw]   = -d sin(psi_m)
F[north, yaw]  =  d cos(psi_m)
F[east, v]     =  dt cos(psi_m)
F[north, v]    =  dt sin(psi_m)
F[v, b_a]      = -dt
F[yaw, b_w]    = -dt
F[east, b_a]   = -0.5 dt F[east, v]
F[north, b_a]  = -0.5 dt F[north, v]
F[east, b_w]   = -0.5 dt F[east, yaw]
F[north, b_w]  = -0.5 dt F[north, yaw]
```

The noise enters through the speed and yaw increments, and each increment also moves the midpoint position by half. The random walk moves only the biases, from the next step on. The noise Jacobian `G`, with columns for the increments of speed, yaw, `b_a` and `b_w`, is:

```text
G = [ 0.5 F[east, v]    0.5 F[east, yaw]    0   0
      0.5 F[north, v]   0.5 F[north, yaw]   0   0
      0                 1                   0   0
      1                 0                   0   0
      0                 0                   1   0
      0                 0                   0   1 ]
```

The covariance update is:

```text
P' = F P F^T + G Q G^T
```

In square-root form, the filter builds the 6×10 array `A = [F L | G sqrt(Q)]`. For each row it applies Givens rotations to the columns, which zero the entries after that row's diagonal. The first six columns then form the new lower-triangular factor `L'`, and `L' L'^T = A A^T = P'`. The rotations preserve `A A^T`, so the factor stays square and the covariance is never formed.

## Update

A GNSS fix updates one axis at a time, east and north in turn. The axis with the larger standard deviation goes first. For an axis `a`, the observation row is `H = e_a^T`, the innovation is `nu = z_a - x_a`, and the innovation variance is `S = P[a, a] + sigma_g^2`. The gain and the update are:

```text
K  = P H^T / S
x' = x + K nu
P' = P - K H P
```

In square-root form, the filter builds the 7×7 array

```text
[ sigma_g   L[a, :]
  0         L      ]
```

where `L[a, :]` is row `a` of `L`. It rotates the first row until its tail is zero. The first entry of that row is then `sqrt(S)`, and the first column below it is `sqrt(S) K`. The lower-right 6×6 block is the factor of `P'`, with `P' = L' L'^T`. The filter keeps that block as returned, without zeroing the upper part.

The gain is `K = c / sqrt(S)`, where `c` is the first column below the pivot. When `K` itself would overflow or underflow, the filter multiplies `c` by `nu / sqrt(S)` instead, so the correction is finite. The reported standard deviations are `std_east = ||L[east, :]||` and `std_north = ||L[north, :]||`, and these equal `sqrt(P[east, east])` and `sqrt(P[north, north])`.

## Observability of the biases

No sensor measures a bias directly. It shows up only as a bend in the GNSS track: an unmodelled `b_a` moves the car by `b_a t^2 / 2` along the heading, and an unmodelled `b_w` by about `v b_w t^2 / 2` across it. So the gyroscope bias needs a moving car, and both need time.

`ekf_consistency_tests` checks this on `DemoDrive`. It starts from a prior 1000 times wider than the default, on noise-free data, with no bias random walk. The covariance is then the Cramér-Rao bound: the smallest deviation that any unbiased estimator can reach from these fixes.

| Time | `b_a`, m/s² | `b_w`, rad/s |
| --- | --- | --- |
| 10 s | 0.12 | 0.025 |
| 20 s | 0.027 | 0.0043 |
| 25 s, start of the outage | 0.016 | 0.0023 |
| 40 s, with fixes throughout | 0.0050 | 0.00059 |
| 65 s, with fixes throughout | 0.0018 | 0.00021 |
| the biases themselves | 0.02 | 0.002 |

Both biases are observable, because the bound falls far below the prior. A parked car is the control: the bound of `b_w` does not move, since its position does not depend on the heading. But before the outage the information is weak: at 25 s the bound is still as large as the bias. That is why criterion 3 depends on how well the start is known, see [accuracy](accuracy.md#the-start-state).

## Consistency of the covariance

The filter is consistent when its covariance matches its real errors. The measure is NEES, the normalised estimation error squared:

```text
NEES = e^T P^-1 e,   e = estimate - truth
```

For a consistent filter with six states it averages 6. A larger average means an overconfident filter, a smaller one an overcautious filter. `ekf_consistency_tests` averages it over 200 seeds, with the start error and the biases drawn from the prior, and requires every average to lie within `6 ± 0.81` (99.9% of the chi-square distribution):

| Time | 200 seeds (the test) | 1000 seeds | 1000 seeds, densities 0.3 and 0.03 |
| --- | --- | --- | --- |
| 10 s | 6.47 | 6.56 | 4.28 |
| 24 s | 6.53 | 6.46 | 3.92 |
| 39 s, end of the outage | 6.18 | 6.25 | 2.31 |
| 60 s | 5.47 | 5.49 | 3.73 |

With 1000 seeds the bounds shrink to `6 ± 0.36`, and two small deviations show:

- The filter is about 9% overconfident early on. The heading prior of 0.2 rad is wide for a linearised filter. With a prior of 0.02 rad and no random walk, the averages are 6.05 to 6.14.
- It is about 9% overcautious at the end, because it allows for a bias random walk that the synthetic IMU does not have. Without the walk the average at 60 s is 6.28.

`accuracy` declares the [start known](accuracy.md#the-start-state), so the test repeats the check with the three start deviations at 0:

| Time | 200 seeds | 1000 seeds | 200 seeds, no random walk | 1000 seeds, no random walk |
| --- | --- | --- | --- | --- |
| 10 s | 6.08 | 6.12 | 6.21 | 6.26 |
| 24 s | 5.83 | 5.59 | 6.41 | 6.19 |
| 39 s, end of the outage | 5.14 | 4.99 | 6.31 | 6.12 |
| 60 s | 4.45 | 4.47 | 6.16 | 6.10 |

The biases are then known better, so the random walk that the synthetic IMU does not have weighs more, and the filter is up to 26% overcautious. The test therefore requires only the upper bound for this start, and both bounds once the random walk is off. Overcautious means that the filter reports a larger error than it makes.

The earlier densities, 0.3 and 0.03, are 60 times those of the sensor. They hid the unmodelled bias and made the filter far too cautious.

The noise was chosen from the sensor and then checked this way. It was not adjusted to reach the targets of criteria 2 and 3.

## Time stepping

`RunEkf` and `RunEkfDynamic` run the same loop. The initial state is at `imu[0].t`. A fix whose time equals `imu[0].t` is applied at the start, and the estimate at that time is marked `updated`. For each later IMU step `[t, t_end)`, every fix with `fix.t <= t_end` is processed in time order. Before each fix, the filter predicts from the current time to `fix.t` and then applies the update. After the last fix, the filter predicts to `t_end`. The estimate at `t_end` is marked `updated` when at least one fix was processed in that step. Fixes earlier than `imu[0].t` or later than the last IMU sample are ignored.

## Interface

```cpp
std::vector<EkfEstimate> RunEkf(std::span<const PlanarImu> imu,
                                std::span<const GnssFix> gnss,
                                const EkfConfig& config = {});

std::vector<EkfEstimate> RunEkfDynamic(std::span<const PlanarImu> imu,
                                       std::span<const GnssFix> gnss,
                                       const DynamicEkfConfig& config = {});
```

`EkfConfig` holds the initial state and biases, the standard deviations listed above, and the noise densities. `DynamicEkfConfig` holds an `EkfConfig` as `filter`, and `state_size`, which must be 6 for this 2D model. Both functions return one `EkfEstimate` per IMU sample. Each estimate has `t`, `state`, `std_east`, `std_north`, `updated`, `accel_bias`, and `gyro_bias`.

With both bias deviations and both random walks set to zero, the biases stay at their initial values and the filter is the earlier four-state model. `kitti_run` and `ref_ekf.py` both run the six-state model; see [the KITTI scenario](kitti-scenario.md#running-the-comparison).

Both series must contain finite values and have strictly increasing times. Empty GNSS gives an IMU-only trajectory. Both functions throw `std::invalid_argument` for invalid inputs or configuration. They throw `std::overflow_error`, or `std::runtime_error`, if the state or covariance overflows at working precision.

## Implementations

Both implementations run the same algorithm: the same prediction, the same Givens reduction, the same update, and the same input checks. A shared template, `PlanarEkfCore<Policy>` in `ekf.h`, holds this code once. The matrix type comes from the policy.

| | Static `PlanarEkf` | Dynamic `PlanarEkfDynamic` |
| --- | --- | --- |
| Header | `include/sensor_fusion/ekf/ekf.h` | `include/sensor_fusion/ekf/ekf_dynamic.h` |
| Matrix type | `Matrix<double, N, M>` with sizes in the type | `Matrix<double, 0, 0>` with sizes set at construction |
| Allocation | None on the filter path | Each step allocates its matrices on the heap |
| Interface | `RunEkf(imu, gnss, EkfConfig)` | `RunEkfDynamic(imu, gnss, DynamicEkfConfig)` |
| State size | 6, fixed by the type | From `DynamicEkfConfig::state_size`, which must be 6 |

What is the same: the model, the formulas, the numbers, the validation, and the exceptions. `ekf_tests` runs the synthetic drive with several seeds through both and checks that the difference in state, biases, and standard deviation is below `1e-9`, and that time and `updated` are equal.

## Known limitations

- The model is planar. It has no pitch, roll, or height. The forward `ax` includes a piece of gravity when the car pitches.
- The yaw is not observed directly. There is no GNSS heading, so yaw and speed are observable only through the position track.
- The bias states are additive offsets. Scale factor and misalignment of the IMU are not modelled, and the noise densities are fixed.
- There is no innovation gating. A GNSS outlier is accepted in full.
- The filter treats the east and north fixes as independent with equal standard deviation. Correlated or unequal errors are not modelled.
- The state size is 6 in both implementations. A dynamic filter with another size is rejected, because the model does not define one.
- The dynamic implementation allocates on each step. Its speed is not the goal of this implementation.
- The Givens reduction handles the square-root factor directly. The posterior factor after an update is kept as returned, so its upper triangle is not zeroed.
