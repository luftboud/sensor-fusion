# Agent notes

Guidance for coding agents working in this repository. The product specification is [docs/project.md](docs/project.md). The Ukrainian version is [docs/ua/project.md](docs/ua/project.md). This file records only the decisions already made.

## What this is

Sensor Fusion Core is a header-only C++20 library that fuses GNSS and IMU with an extended Kalman filter, plus a comparison of static matrices, dynamic matrices, SIMD, and batched parallelism. Eigen and filterpy are external references for correctness and speed. They are not dependencies of the library. CMake looks for Eigen only for `eigen_bench` and `eigen_ekf_tests`, and skips both without it.

## Decisions

- Language standard is C++20. Keep `CMAKE_CXX_EXTENSIONS` off.
- The core lives under `include/sensor_fusion/` and is header-only. The application entry points are under `apps/report/` and `apps/cli/`.
- `sensor_fusion_cli` in `apps/cli/main.cpp` writes the trajectory CSV and metrics JSON for KITTI or NMEA/IMU logs. Keep stdout empty and use exit codes 0 (success), 1 (data/I/O), and 2 (usage). See [README.md](README.md#command-line).
- Future code uses the namespace `sensor_fusion`.
- CMake is a single root [`CMakeLists.txt`](CMakeLists.txt). The current target is the interface library `sensor_fusion` (`sensor_fusion::sensor_fusion`). Do not import the course lab template, PVS Studio, or sanitizer option blocks. AddressSanitizer and UndefinedBehaviorSanitizer are CI flags in [`.github/workflows/ci.yml`](.github/workflows/ci.yml) only.
- Commits, branch names, and rebase merges follow [CONTRIBUTING.md](CONTRIBUTING.md). Do not add a clang-format config or a format check.
- CI is [`.github/workflows/ci.yml`](.github/workflows/ci.yml) (GCC, Clang, sanitizers) and [`.github/workflows/lint.yml`](.github/workflows/lint.yml) (clang-tidy, commit subjects, pull-request branch names, actionlint). clang-tidy settings are in [`.clang-tidy`](.clang-tidy). It skips until a `.cpp` file exists.
- Test, benchmark, and CLI targets are added with the first code that needs them. `tests/` is reserved and empty. Do not FetchContent a test framework, and do not call `enable_testing()`, until the first real test.
- Do not add `benchmarks/` until that work is requested. Weeks 7–8 cover benchmarks. Python is for the filterpy check, the three-trajectory figure, and the report orchestrator `tools/report.py`.
- `tools/report.py` builds, runs `ctest`, `accuracy`, `kitti_run` and `ref_ekf.py --own --json`, reads their JSON and writes `docs/report/*.md`. It holds no criterion formula: numbers come from the C++ programs and `ref_ekf.py`, targets from [`targets.h`](include/sensor_fusion/ekf/targets.h), which it reads with a regex. A result that did not run is never shown as met. A new criterion gets its numbers from a program's JSON and its target from `targets.h`.
- Raw datasets are local only. See [data/README.md](data/README.md). Do not commit files under `data/` other than that README.

## Layout

| Path                         | Role                                                                                                                                                                                                                                                                                                 |
| ---------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `include/sensor_fusion/io/`  | NMEA parser, IMU reader, KITTI loader and scenario, GNSS CSV reader                                                                                                                                                                                                                                  |
| `include/matrix`             | Compile-time-sized matrix library                                                                                                                                                                                                                                                                    |
| `include/sensor_fusion/ekf/` | 2D EKF: static `PlanarEkf` and `RunEkf` (`ekf.h`), dynamic-matrix `PlanarEkfDynamic` and `RunEkfDynamic` (`ekf_dynamic.h`), scenario types (`state.h`, `scenario.h`), accuracy metrics (`metrics.h`). The model is in [`docs/ekf-model.md`](docs/ekf-model.md). An optional 3D model is a later task |
| `include/sensor_fusion/sim/` | Synthetic 2D drive (`synthetic_drive.h`) that fills a `Scenario`                                                                                                                                                                                                                                     |
| `apps/report/`               | `kitti_run.cpp`: EKF on a KITTI drive, estimates CSV for the filterpy comparison                                                                                                                                                                                                                     |
| `apps/cli/`                  | `sensor_fusion_cli`: log to trajectory and metrics                                                                                                                                                                                                                                                     |
| `tools/`                     | `report.py`: runs every check and writes the report; `kitti_oxts_survey.py`; `requirements.txt` for the Python tools                                                                                                                                                                                |
| `docs/report/`               | Generated by `tools/report.py`: `summary.md`, `accuracy.md`, `kitti.md`. Do not edit by hand                                                                                                                                                                                                         |
| `tests/`                     | Tests, mirroring the headers once a framework is chosen                                                                                                                                                                                                                                              |
| `docs/project.md`            | Full specification, schedule, and success criteria                                                                                                                                                                                                                                                   |
| `data/`                      | Local KITTI dump and the recorded track; gitignored except the README                                                                                                                                                                                                                                |

## Build

```bash
cmake -S . -B build
```

CMake 3.20 or newer. Configuration produces no binaries yet.

## Do not implement yet

Do not add the NMEA parser, IMU or KITTI readers, or benchmarks unless a task asks for that work. The 2D EKF predict and update, in both the static and the dynamic implementation, and the 2D scenario types in `include/sensor_fusion/ekf/` are already in place. Identifiers, comments stay in English.
