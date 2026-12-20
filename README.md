# Sensor Fusion Core

A header-only C++20 library that fuses GNSS and IMU measurements with an extended Kalman filter.

Cheap GNSS receivers are off by several meters and drop out in tunnels, dense streets, and under interference. An IMU keeps producing data, but its estimate drifts. Between satellite fixes the filter integrates the IMU; each GNSS update removes the drift that has built up. The aim is to hold position through outages of tens of seconds.

Matrix sizes in the filter core are known at compile time, so the library is also a place to compare modern C++ approaches: a hand-written static-size matrix library against dynamic matrices, SIMD, and a batched parallel run. Eigen and filterpy are correctness and speed references. They are not build dependencies.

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
  apps/cli/      future CLI entry point (apps/cli/main.cpp)
  tests/
  docs/project.md
  docs/ua/project.md   Ukrainian specification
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
  data/README.md
```

The EKF model, with its equations, state, noise, interface, both implementations, and known limits, is on one page: [docs/ekf-model.md](docs/ekf-model.md). The Ukrainian version is [docs/ua/ekf-model.md](docs/ua/ekf-model.md).

`benchmarks/` (weeks 7–8) is not in the tree yet. It will be added with that work. Python lives in `foreign_impl/ref_ekf.py` (the filterpy reference) and `tools/` (the report script and the KITTI survey).

## Build

The library is an interface target. Configuration succeeds; there is nothing to compile until the first headers and the CLI exist.

```bash
cmake -S . -B build
```

Requires CMake 3.20 or newer and a C++20 compiler.

Datasets stay on disk and are not committed. See [data/README.md](data/README.md).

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
