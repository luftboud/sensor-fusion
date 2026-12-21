#ifndef SENSOR_FUSION_EKF_TARGETS_H_
#define SENSOR_FUSION_EKF_TARGETS_H_

// The targets of the success criteria in docs/project.md. Every report reads
// them from here, so a target is changed in one place.
//
// tools/report.py reads this file with a regular expression, so keep every
// target on one line in the form
//   inline constexpr double kName = <number literal>;

namespace sensor_fusion {

// Criterion 1, on the KITTI drive: the largest absolute difference between
// the C++ filter and filterpy, over east, north, yaw, speed and the two
// position standard deviations of both runs (with every fix and with the
// outage). Metres, radians and metres per second; the same bound for each.
inline constexpr double kCriterion1MaxDifference = 1e-9;

// Criterion 2, on the synthetic drive: the filter RMSE over the whole route
// is at least this fraction below the RMSE of the raw GNSS fixes. 0.3 is 30%.
inline constexpr double kCriterion2MinReduction = 0.3;

// Criterion 3, on the synthetic drive: after the outage, the error without
// the correction is at least this many times the error with it.
inline constexpr double kCriterion3MinRatio = 3.0;

// Criterion 4: the static filter's step is faster than the dynamic one's.
// The speedup is the mean time of the dynamic step over the mean time of the
// static step, from ekf_bench in a Release build. It must be above this value
// for Predict and for Update, in the SIMD build and in the scalar build.
inline constexpr double kCriterion4MinStaticSpeedup = 1.0;

// Criterion 5: at every measured worker count, the speedup T1 / T_workers is
// at least this fraction of the hardware ceiling for that count: the sum of the
// fastest CPUs, each measured alone, per core class and with SMT (see
// docs/batch-scaling.md). Where the ceiling cannot be measured, the raw
// efficiency T1 / (workers * T_workers) meeting it is enough, since the
// ceiling is never above the worker count.
inline constexpr double kCriterion5MinEfficiency = 0.7;

// Criterion 5, comparison with Eigen: the same filter on Eigen matrices
// (benchmarks/eigen_ekf.h) agrees with the static filter within this bound,
// over the state, the position standard deviations and the biases of the
// synthetic drives. The same bound as criterion 1.
inline constexpr double kCriterion5MaxEigenDifference = 1e-9;

// Criterion 6: nmea_tests runs at least this fraction of the lines, and at
// least this fraction of the branches, of include/sensor_fusion/io/nmea/.
// Measured with llvm-cov source-based coverage. 0.95 is 95%.
inline constexpr double kCriterion6MinCoverage = 0.95;

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_EKF_TARGETS_H_
