# Sensor Fusion Core

A header-only C++20 library that fuses GNSS and IMU measurements with an extended Kalman filter.

Cheap GNSS receivers are off by several meters and drop out in tunnels, dense streets, and under interference. An IMU keeps producing data, but its estimate drifts. Between satellite fixes the filter integrates the IMU; each GNSS update removes the drift that has built up. The aim is to hold position through outages of tens of seconds.

Matrix sizes in the filter core are known at compile time, so the library is also a place to compare modern C++ approaches: a hand-written static-size matrix library against dynamic matrices, SIMD, and a batched parallel run. Eigen and filterpy are correctness and speed references. They are not dependencies of the library.

The full project specification, week plan, and success criteria are in [docs/project.md](docs/project.md). The Ukrainian version is [docs/ua/project.md](docs/ua/project.md).

## Goals

- A 2D EKF that runs on a full dataset and reports a trajectory with covariances, matching filterpy within numerical error.
- Position RMSE at least 30% below raw GNSS.
- After a 15-second GNSS outage, error at reacquisition at least 3× smaller than dead reckoning without the filter.
- Three optimization approaches measured; static matrices speed up a filter step, with no allocations on the hot path.
- A batched run that scales across cores at 70% efficiency or better, compared with Eigen.
- An NMEA parser that rejects corrupt records, covered by tests.
- A documented library, a CLI from log to trajectory and metrics, one figure with three trajectories, and a report of accuracy and performance.

## Repository layout

```text
sensor-fusion/
  CMakeLists.txt
  README.md
  AGENTS.md
  CONTRIBUTING.md
  .clang-tidy
  .github/workflows/   CI build, sanitizers, and lint
  include/sensor_fusion/
    io/          NMEA, IMU, KITTI, and GNSS CSV readers
    matrix/      compile-time-sized matrices
    ekf/         2D EKF (static and dynamic), scenario types, and accuracy metrics; 3D if time allows
    sim/         synthetic 2D drive that fills a scenario
  apps/report/   kitti_run: EKF on a KITTI drive for the filterpy comparison; batch_scaling: criterion 5
  apps/cli/      sensor_fusion_cli: NMEA + IMU or KITTI to trajectory and metrics
  benchmarks/    ekf_bench: criterion 4; eigen_bench: the comparison with Eigen of criterion 5
  tests/
  docs/project.md
  docs/ua/project.md   Ukrainian specification
  docs/nmea-parser.md      NMEA parser: what it rejects, tests, coverage (criterion 6)
  docs/ua/nmea-parser.md   NMEA parser, in Ukrainian
  docs/ekf-model.md         EKF model: equations, state, noise, interface, limits
  docs/ua/ekf-model.md      EKF model, in Ukrainian
  docs/ekf-scenario.md
  docs/ua/ekf-scenario.md   2D scenario types, in Ukrainian
  docs/synthetic-drive.md
  docs/ua/synthetic-drive.md   synthetic drive, in Ukrainian
  docs/kitti-scenario.md
  docs/ua/kitti-scenario.md   KITTI drive as a scenario, in Ukrainian
  docs/metrics.md
  docs/ua/metrics.md   accuracy metrics, in Ukrainian
  docs/batch-scaling.md      batch scaling: method and measurements
  docs/ua/batch-scaling.md   batch scaling, in Ukrainian
  docs/eigen-comparison.md      the filter on Eigen matrices: method and measurements
  docs/ua/eigen-comparison.md   comparison with Eigen, in Ukrainian
  data/README.md
```

The EKF model, with its equations, state, noise, interface, both implementations, and known limits, is on one page: [docs/ekf-model.md](docs/ekf-model.md). The Ukrainian version is [docs/ua/ekf-model.md](docs/ua/ekf-model.md).

Python lives in `foreign_impl/ref_ekf.py` (the filterpy reference) and `tools/` (the report script and the KITTI survey).

## Build

The library is an interface target. Build the command-line and report programs with CMake.

```bash
cmake -S . -B build
cmake --build build
```

Requires CMake 3.20 or newer and a C++20 compiler. [Eigen](https://eigen.tuxfamily.org) is optional: with it (`brew install eigen` or `sudo apt-get install libeigen3-dev`) CMake also builds `eigen_bench` and `eigen_ekf_tests` for the comparison of criterion 5, see [docs/eigen-comparison.md](docs/eigen-comparison.md).

Datasets stay on disk and are not committed. See [data/README.md](data/README.md).

## Command line

```bash
cmake --build build --target sensor_fusion_cli
./build/sensor_fusion_cli --help
./build/sensor_fusion_cli --nmea position.nmea --imu motion.csv --out build/recording
./build/sensor_fusion_cli --kitti path/to/drive/oxts --out build/kitti-cli
ctest --test-dir build -R sensor_fusion_cli_tests --output-on-failure
```

### NMEA and IMU logs

The NMEA log contains checksummed GGA and/or RMC sentences. The CLI skips corrupt sentences, unsupported types and records without a valid fix. It keeps the first valid fix at each timestamp, handles UTC midnight rollover and uses the first valid fix as the local east/north origin and time zero.

The IMU log is a CSV with the header `t,ax,wz`. For example:

```csv
t,ax,wz
0,0.04,0
0.1,0.06,0.012
```

Use strictly increasing timestamps in seconds relative to the first valid NMEA fix. IMU samples may precede time zero. At least one fix must fall in the IMU time range. The CSV uses forward acceleration in m/s² and yaw rate in rad/s, with positive rotation to the left. The initial heading and speed default to zero. Set `--initial-yaw RAD` (east = 0, counterclockwise positive) and `--initial-speed M/S` when the recording starts in motion or with a known heading.

### KITTI

Pass the OXTS directory containing `timestamps.txt` and `data/`, or its parent drive directory. The first OXTS sample supplies the initial yaw and forward speed. The EKF uses the OXTS forward acceleration, yaw rate and projected positions. The position RMSE measures agreement with those same OXTS positions. Use the [KITTI report workflow](docs/kitti-scenario.md#running-the-comparison) for the comparison with noisy GNSS and a simulated outage.

### Output and exit codes

The output directory defaults to `build/cli`. The CLI writes `trajectory.csv` with one row per IMU sample and the header `t,east,north,yaw,v,std_east,std_north,updated`. The last column is `1` if the filter used at least one GNSS fix at that step. `metrics.json` records the source, sample count, duration, fix counts and updated-step count. `position_rmse_vs_oxts_m` is a number for KITTI and `null` for NMEA/IMU logs.

The CLI leaves stdout empty and sends help, a short run summary and errors to stderr. Exit codes are `0` for success or help, `1` for input, EKF or output errors, and `2` for invalid arguments.

## Report

`tools/report.py` builds the project, runs the tests and every measuring program, and checks the results against the success criteria. It prints one table and writes [docs/report/summary.md](docs/report/summary.md), `accuracy.md` and `kitti.md`. The KITTI part needs the drive in `data/` and a Python with `tools/requirements.txt`.

```bash
python tools/report.py --python .venv/bin/python
```

Only `met` is a pass. `not run`, `not measured`, `stale` and `partial` are not. `--strict` makes any of them exit with status 1.

### Parallel EKF

Include `sensor_fusion/ekf/ekf_batch.h` and call `RunEkfBatch(drives, worker_count, config)` with a sequence of `Scenario` objects. Each result is the trajectory for the drive at the same index, and it is the same for every worker count. For synthetic runs, generate one scenario per seed before calling the batch API.

`batch_scaling` measures criterion 5: at least 70% of the hardware ceiling, which it measures by running each core class alone with CPU affinity. It also records the machine in its JSON (core classes, SMT, clocks, the CPUs this process may use) and the load of other processes before and after the runs. On macOS there is no CPU affinity, so only a raw efficiency of 70% or more can pass there. Use a Release build:

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
python tools/report.py --build-dir build-release --python .venv/bin/python
```

The method, the run on an Intel i9-13980HX and the per-core-kind runs with `taskset` are in [docs/batch-scaling.md](docs/batch-scaling.md) ([Ukrainian](docs/ua/batch-scaling.md)). The machine, load and affinity code is tested on macOS and Linux; the Windows code has not been run.

## Contributing

Branch names, commit messages, and rebase merges are described in [CONTRIBUTING.md](CONTRIBUTING.md). GitHub Actions runs the build, sanitizers, and lint checks on every push and pull request.
