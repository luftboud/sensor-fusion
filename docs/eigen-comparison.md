# Comparison with Eigen

Success criterion 5 of [the project](project.md) ends with "the speed is compared with Eigen and analyzed". The scaling half is in [batch-scaling.md](batch-scaling.md). This page is the Eigen half: `benchmarks/eigen_bench.cpp`, with the filter on Eigen matrices in `benchmarks/eigen_ekf.h`.

Eigen is a reference, not a dependency of the library. CMake looks for it with `find_package(Eigen3 CONFIG)` and builds `eigen_bench` and `eigen_ekf_tests` only when it finds it. CI installs `libeigen3-dev`.

## Method

`PlanarEkfCore` in [ekf.h](../include/sensor_fusion/ekf/ekf.h) takes every matrix from a policy. `PlanarEkf` and `PlanarEkfDynamic` use the static and the dynamic matrices of `include/matrix`. `eigen_ekf.h` adds two more policies:

| Filter | Matrices |
| --- | --- |
| `static` | `Matrix<double, N, M>` from `include/matrix` |
| `dynamic` | `Matrix<double, 0, 0>` from `include/matrix`, on the heap |
| `eigen_fixed` | `Eigen::Matrix<double, N, M>` |
| `eigen_dynamic` | `Eigen::MatrixXd`, on the heap |

The four filters run the same `Predict` and `Update` code. The Eigen policies use Eigen for the matrix product, for the block assembly (`hconcat` and `vconcat` with Eigen's comma initializer) and for the Givens rotations of the square-root update (`Eigen::JacobiRotation::makeGivens` and `applyOnTheRight`). So the times differ only by the matrix library, not by the algorithm.

The comparison would mean nothing if the Eigen filter computed something else. Two checks keep it honest:

- `eigen_ekf_tests` runs both Eigen filters and `RunEkf()` on 10 synthetic drives with and without the outage. The state, the position standard deviations and the biases must agree within `kCriterion5MaxEigenDifference = 1e-9` from [targets.h](../include/sensor_fusion/ekf/targets.h), the bound of criterion 1. They also reject the same invalid inputs.
- `eigen_bench` repeats the check on the 20 drives of [accuracy](accuracy.md) before it times anything, and writes the largest difference into its JSON. `tools/report.py` compares it with the same bound.

The timing follows `ekf_bench`: a filter primed on 1000 IMU steps of the demo drive, 3 warm-up and 31 timed repeats of 1000 calls, and a fresh copy of the primed filter before each repeat, made outside the timer. All four filters, and the matrix operations of sizes 4 and 6, are measured in one process, so that one run compares them under the same conditions.

## Running

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --target eigen_bench
build-release/eigen_bench --out build-release/report/ekf_bench
```

`tools/report.py` does this in `<build>/bench`, adds the tables to [benchmarks.md](report/benchmarks.md) and judges criterion 5. The Eigen half passes when the filters agree within the bound and the times come from an optimized build. Without Eigen the report says that the comparison did not run, and criterion 5 is at most `partial`.

## Result at the time of writing

Apple M4 (4 performance and 6 efficiency cores), macOS, Apple clang 21, `-O3 -DNDEBUG`, Eigen 5.0.1 with NEON, 2026-12-21. Nanoseconds per call, mean ± standard deviation of the repeats. A ratio above 1x means that Eigen is slower.

The filters agree within 3.3e-12, for both Eigen filters.

| Step | static | dynamic | Eigen fixed | Eigen dynamic | Eigen fixed / static | Eigen dynamic / dynamic |
| --- | --- | --- | --- | --- | --- | --- |
| predict | 380.7 ± 5.6 | 662.7 ± 6.8 | 411.7 ± 2.7 | 576.4 ± 6.9 | 1.08x | 0.87x |
| update | 172.2 ± 1.9 | 401.8 ± 18.1 | 164.3 ± 2.9 | 452.1 ± 11.3 | 0.95x | 1.13x |

| Size | Operation | static | dynamic | Eigen fixed | Eigen dynamic | Eigen fixed / static |
| --- | --- | --- | --- | --- | --- | --- |
| 4x4 | multiply | 2.6 | 37.6 | 2.1 | 28.2 | 0.81x |
| 4x4 | add | 1.6 | 13.9 | 1.5 | 11.8 | 0.96x |
| 4x4 | inverse | 34.6 | 77.2 | 6.7 | 234.0 | 0.19x |
| 6x6 | multiply | 7.6 | 220.1 | 6.8 | 61.7 | 0.90x |
| 6x6 | add | 5.5 | 23.4 | 3.3 | 19.4 | 0.60x |
| 6x6 | inverse | 86.8 | 176.1 | 218.0 | 315.8 | 2.51x |

Other processes kept 1.2 to 1.5 of the 10 CPUs busy during this run, so single rows can be off. The 6x6 dynamic product of `include/matrix` took 98.9 ns in an earlier run on the same machine. The generated [benchmarks.md](report/benchmarks.md) has the numbers of the last report run.

## Analysis

- **Fixed sizes: the filter step is as fast as with Eigen.** Predict is 8% slower and update 5% faster on fixed-size Eigen matrices. The step is mostly Givens rotations, block copies and scalar code. Its single 6x6 product takes about 7 ns of the 380 ns of a predict, so Eigen's faster kernels hardly show.
- **Single operations: Eigen is faster on the product and the sum.** It is 10–20% faster on the product and up to 40% faster on the 6x6 sum, through its expression templates and explicit NEON code.
- **The inverse depends on the size.** Eigen inverts fixed matrices up to 4x4 with closed formulas (`compute_inverse<..., 4>` in `Eigen/src/LU/InverseImpl.h`), five times faster than our elimination. Larger and dynamic matrices go through `PartialPivLU`, which is slower than ours at these sizes. The filter never inverts a matrix: the square-root form divides only by the scalar innovation deviation.
- **Dynamic sizes cost about as much in both libraries.** Every step allocates its matrices on the heap, so both dynamic filters take 1.4 to 2.8 times as long as the fixed ones. Eigen's dynamic update is 13% slower than ours, and its dynamic predict 13% faster.
- **Correctness.** The filter on Eigen matrices agrees with ours to 3.3e-12 over 20 drives of 6500 steps. That is rounding: the Givens rotations of the two libraries order their operations differently.

So a hand-written static matrix library is enough for a filter of this size. Its advantage over dynamic matrices, criterion 4, is the same with Eigen: fixed sizes remove the allocations, and those cost more than any difference between the two libraries.

## Limits

- One machine and one compiler at the time of writing. The report shows the numbers of the machine it runs on.
- One filter size, 6 states. Eigen's blocked kernels gain more on larger matrices, which this filter does not have.
- Eigen is used at its defaults. Its vectorization is on, and nothing else is tuned.
