# Profiling Predict and Update

Success criterion 4 compares the static and dynamic filter implementations (`PlanarEkf` and `PlanarEkfDynamic`) and `.ekf_dynamic.h`.

## Method

We profiled deterministically with `valgrind --tool=callgrind` (`Ir`, instruction fetches) and annotated with `callgrind_annotate`.

Each mode runs the same setup as `benchmarks/ekf_bench.cpp`: a filter primed on 1000 IMU steps of `DemoDrive()`, followed by 50,000 calls to either `Predict` or `Update` compiled with `g++ 13.3.0 -std=c++20 -O3 -DNDEBUG -g -fno-omit-frame-pointer` (SSE2 enabled).

## Instruction counts per call

| Step | Static (`Ir`/call) | Dynamic (`Ir`/call) | Dynamic / Static (`Ir`) |
| --- | --- | --- | --- |
| `Predict` | 7,397 | 12,606 | 1.70x |
| `Update` | 3,702 | 9,620 | 2.60x |

## Where time is spent

### Static `Predict` (369.8M `Ir` over 50,000 calls)

- **`givens_reduce_row<6, 10>` — 63.8%**: QR triangularization of `[F L | G sqrt(Q)]` (6 rows, ~30 non-zero rotations per step). Almost half of this cost is `std::hypot` (`libm.so`), even though `givens_reduce_row` already scales `pivot` and `entry` by `max(|pivot|, |entry|)` before calling `std::hypot`.
- **`CheckNumerics` / `RowNorm` — 18.4%**: called once per `Predict` across all 6 rows of `covariance_root_` (5 `std::hypot` calls per row, 30 per `Predict`).
- **`operator*` (`6x6 * 6x6`) — 7.1%**: propagating `transition * covariance_root_` via the SSE2 path.
- **`sincos` (`std::cos`/`std::sin`) — 2.0%**: midpoint yaw trigonometry.

### Static `Update` (185.1M `Ir` over 50,000 calls)

- **`RowNorm` + `std::hypot` (`StateStd` and `CheckNumerics`) — 51.6%**: `Update` calls `StateStd` twice to pick the larger axis (`kEast` vs `kNorth`) and `CheckNumerics` once across all 6 rows, totaling 8 `RowNorm` calls = **40 `std::hypot` calls per `Update`**, including over zero entries above the diagonal of `L`.
- **`CorrectPosition` (called twice) — 47.9%**: block assembly (`hconcat`, `vconcat`), `givens_reduce_row` (only ~2 non-zero rotations per `CorrectPosition` because `L` is lower-triangular), and `std::fma` state updates.

### Dynamic `Predict` (630.3M `Ir` over 50,000 calls)

- **`givens_reduce_row<0, 0>` — 45.0%**: 283.4M `Ir` vs 235.8M `Ir` in static (+20%) due to runtime row/column bounds and `std::vector` indexing.
- **`CheckNumerics` (`RowNorm<0, 0>`) — 24.4%**: 153.5M `Ir` vs ~68M `Ir` in static (>2x). With compile-time sizes, `RowNorm` is constant-folded and inlined; with dynamic `Matrix<double, 0, 0>`, it executes as a recursive function call.
- **`operator*` (`6x6 * 6x6`) — 15.2%**: 96.0M `Ir` vs 26.4M `Ir` in static (3.6x) because runtime dimensions prevent unrolling and add allocation/stride overhead.
- **`hconcat` and heap allocations — ~12%**: `Predict` performs 4 heap allocations per step (`Identity`, `MakeTall`, `operator*`, `hconcat`), adding `operator new`/`malloc`, `operator delete`/`free`, and `__memset_avx2_unaligned_erms` zero-initialization.

### Dynamic `Update` (481.0M `Ir` over 50,000 calls)

- **`CorrectPosition` (called twice) — 70.5%** (338.9M `Ir` vs ~89M `Ir` in static):
  - **Heap allocation and `std::vector` lifecycle (~21% of `Update`)**: `CorrectPosition` allocates 6 dynamic matrices per call (`MakeScalar`, `MakeRow`, `hconcat`, `MakeColumn`, `hconcat`, `vconcat`) = **12 `malloc`/`free` pairs per `Update`**, plus zero-initialization (`memset`).
  - **`hconcat` — 17.0%**: dynamic block copies and bounds checks.
  - **`givens_reduce_row<0, 0>` — 11.9%**: 57.2M `Ir`.
- **`RowNorm` + `std::hypot` (`StateStd` and `CheckNumerics`) — 22.5%**: 108.0M `Ir` (recursive `RowNorm` + 40 `std::hypot` calls).

## Conclusion

1. **In the static filter, `std::hypot` is the dominant instruction-level bottleneck**, accounting for ~40% of `Predict` instructions and ~48% of `Update` instructions (called both inside `givens_reduce_row` on already-scaled inputs and 30–40 times per step inside `RowNorm` / `CheckNumerics`). Replacing `std::hypot(x, y)` on pre-scaled values in `givens_reduce_row` with `std::sqrt(x * x + y * y)` and avoiding `std::hypot` over the upper-triangular zeros in `RowNorm` are the largest remaining single-step optimizations.

2. **In the dynamic filter, heap allocations and lost compile-time unrolling explain the higher instruction counts.** The dynamic implementation performs 1.70x more instructions in `Predict` and 2.60x more instructions in `Update`. `Update` is especially affected because `CorrectPosition` combines short arithmetic operations with repeated dynamic matrix allocation, while `Predict` remains dominated by Givens rotations and `std::hypot` in both implementations.