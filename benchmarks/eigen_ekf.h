// The planar EKF of include/sensor_fusion/ekf/ekf.h on Eigen matrices, for
// the comparison of criterion 5.
//
// PlanarEkfCore takes every matrix from a policy. The policies here give it
// Eigen storage, Eigen's matrix product and Eigen's Givens rotations, so the
// filter algorithm is the same code as PlanarEkf and PlanarEkfDynamic, and
// only the matrix library differs. Eigen is a reference, not a dependency of
// the library: only eigen_bench and eigen_ekf_tests include this header.

#ifndef SENSOR_FUSION_BENCHMARKS_EIGEN_EKF_H_
#define SENSOR_FUSION_BENCHMARKS_EIGEN_EKF_H_

#include <Eigen/Core>
#include <Eigen/Jacobi>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/ekf/state.h"

namespace sensor_fusion::eigen_ekf {

// The size of a block made of two blocks: Eigen::Dynamic when either is.
constexpr int SumSize(int a, int b) {
  return a == Eigen::Dynamic || b == Eigen::Dynamic ? Eigen::Dynamic : a + b;
}

// An Eigen matrix with the interface PlanarEkfCore uses: element access by
// std::size_t, rows() and cols(). Rows and Cols are Eigen sizes, a count or
// Eigen::Dynamic. Every matrix starts at zero, as include/matrix does.
template <int Rows, int Cols>
class EigenMatrix {
 public:
  using Storage = Eigen::Matrix<double, Rows, Cols>;

  EigenMatrix(std::size_t rows, std::size_t cols)
      : value_(Storage::Zero(Index(rows), Index(cols))) {}
  explicit EigenMatrix(Storage value) : value_(std::move(value)) {}

  double& operator()(std::size_t row, std::size_t col) {
    return value_(Index(row), Index(col));
  }
  double operator()(std::size_t row, std::size_t col) const {
    return value_(Index(row), Index(col));
  }
  [[nodiscard]] std::size_t rows() const {
    return static_cast<std::size_t>(value_.rows());
  }
  [[nodiscard]] std::size_t cols() const {
    return static_cast<std::size_t>(value_.cols());
  }

  Storage& value() { return value_; }
  [[nodiscard]] const Storage& value() const { return value_; }

  static Eigen::Index Index(std::size_t i) {
    return static_cast<Eigen::Index>(i);
  }

 private:
  Storage value_;
};

// PlanarEkfCore finds these by argument-dependent lookup.

template <int Rows, int Inner, int Cols>
EigenMatrix<Rows, Cols> operator*(const EigenMatrix<Rows, Inner>& a,
                                  const EigenMatrix<Inner, Cols>& b) {
  if (a.cols() != b.rows()) {
    throw std::invalid_argument("product: inner sizes differ");
  }
  return EigenMatrix<Rows, Cols>(a.value() * b.value());
}

template <int Rows, int LeftCols, int RightCols>
EigenMatrix<Rows, SumSize(LeftCols, RightCols)> hconcat(
    const EigenMatrix<Rows, LeftCols>& left,
    const EigenMatrix<Rows, RightCols>& right) {
  if (left.rows() != right.rows()) {
    throw std::invalid_argument("hconcat: row counts differ");
  }
  EigenMatrix<Rows, SumSize(LeftCols, RightCols)> result(
      left.rows(), left.cols() + right.cols());
  result.value() << left.value(), right.value();
  return result;
}

template <int TopRows, int BottomRows, int Cols>
EigenMatrix<SumSize(TopRows, BottomRows), Cols> vconcat(
    const EigenMatrix<TopRows, Cols>& top,
    const EigenMatrix<BottomRows, Cols>& bottom) {
  if (top.cols() != bottom.cols()) {
    throw std::invalid_argument("vconcat: column counts differ");
  }
  EigenMatrix<SumSize(TopRows, BottomRows), Cols> result(
      top.rows() + bottom.rows(), top.cols());
  result.value() << top.value(), bottom.value();
  return result;
}

// The reduction of givens_reduce_row() in include/matrix/matrix.h, with
// Eigen's rotation: every entry of `row` after pivot_col becomes zero, and
// the pivot nonnegative. Eigen rotates whole columns. The entries above
// `row` in those columns are already zero in the filter, so the result is
// the same up to rounding.
template <int Rows, int Cols>
void givens_reduce_row(EigenMatrix<Rows, Cols>& m, std::size_t row,
                       std::size_t pivot_col) {
  for (std::size_t col = pivot_col + 1; col < m.cols(); ++col) {
    const double entry = m(row, col);
    if (entry == 0.0) {
      continue;
    }
    const double pivot = m(row, pivot_col);
    if (!std::isfinite(pivot) || !std::isfinite(entry)) {
      throw std::overflow_error("Givens rotation overflowed");
    }
    Eigen::JacobiRotation<double> rotation;
    rotation.makeGivens(pivot, entry);
    m.value().applyOnTheRight(EigenMatrix<Rows, Cols>::Index(pivot_col),
                              EigenMatrix<Rows, Cols>::Index(col), rotation);
    m(row, col) = 0.0;
  }
}

inline constexpr int kStates = static_cast<int>(internal::kPlanarStateSize);
inline constexpr int kInputs = static_cast<int>(internal::kPlanarNoiseInputs);

// Fixed sizes, like StaticMatrixPolicy. The size arguments are ignored.
struct EigenFixedPolicy {
  using Square = EigenMatrix<kStates, kStates>;
  using Tall = EigenMatrix<kStates, kInputs>;

  static Square MakeSquare(std::size_t /*size*/) {
    return {internal::kPlanarStateSize, internal::kPlanarStateSize};
  }
  static Tall MakeTall(std::size_t /*size*/) {
    return {internal::kPlanarStateSize, internal::kPlanarNoiseInputs};
  }
  static EigenMatrix<1, 1> MakeScalar() { return {1, 1}; }
  static EigenMatrix<1, kStates> MakeRow(std::size_t /*size*/) {
    return {1, internal::kPlanarStateSize};
  }
  static EigenMatrix<kStates, 1> MakeColumn(std::size_t /*size*/) {
    return {internal::kPlanarStateSize, 1};
  }
  static Square Identity(std::size_t /*size*/) {
    return Square(Square::Storage::Identity());
  }
};

// Runtime sizes on the heap, like DynamicMatrixPolicy.
struct EigenDynamicPolicy {
  using Square = EigenMatrix<Eigen::Dynamic, Eigen::Dynamic>;
  using Tall = Square;

  static Square MakeSquare(std::size_t n) { return {n, n}; }
  static Tall MakeTall(std::size_t n) {
    return {n, internal::kPlanarNoiseInputs};
  }
  static Square MakeScalar() { return {1, 1}; }
  static Square MakeRow(std::size_t n) { return {1, n}; }
  static Square MakeColumn(std::size_t n) { return {n, 1}; }
  static Square Identity(std::size_t n) {
    return Square(Square::Storage::Identity(Square::Index(n), Square::Index(n)));
  }
};

class PlanarEkfEigen : public internal::PlanarEkfCore<EigenFixedPolicy> {
 public:
  using Base = internal::PlanarEkfCore<EigenFixedPolicy>;
  explicit PlanarEkfEigen(const EkfConfig& config) : Base(config) {}
};

class PlanarEkfEigenDynamic
    : public internal::PlanarEkfCore<EigenDynamicPolicy> {
 public:
  using Base = internal::PlanarEkfCore<EigenDynamicPolicy>;
  explicit PlanarEkfEigenDynamic(const EkfConfig& config)
      : Base(config, internal::kPlanarStateSize) {}
};

// RunEkf() on Eigen matrices: the same inputs, outputs and validation.
inline std::vector<EkfEstimate> RunEkfEigen(std::span<const PlanarImu> imu,
                                            std::span<const GnssFix> gnss,
                                            const EkfConfig& config = {}) {
  PlanarEkfEigen filter(config);
  return internal::RunSeries(filter, imu, gnss);
}

inline std::vector<EkfEstimate> RunEkfEigenDynamic(
    std::span<const PlanarImu> imu, std::span<const GnssFix> gnss,
    const EkfConfig& config = {}) {
  PlanarEkfEigenDynamic filter(config);
  return internal::RunSeries(filter, imu, gnss);
}

// The largest absolute difference between two runs, over the state, the two
// position standard deviations and the two biases. Infinity when the runs
// differ in length, in time or in the steps that consumed a fix.
inline double MaxDifference(const std::vector<EkfEstimate>& a,
                            const std::vector<EkfEstimate>& b) {
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  if (a.size() != b.size()) {
    return kInfinity;
  }
  double largest = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    const EkfEstimate& x = a[i];
    const EkfEstimate& y = b[i];
    if (x.t != y.t || x.updated != y.updated) {
      return kInfinity;
    }
    for (const double difference :
         {x.state.east - y.state.east, x.state.north - y.state.north,
          x.state.yaw - y.state.yaw, x.state.v - y.state.v,
          x.std_east - y.std_east, x.std_north - y.std_north,
          x.accel_bias - y.accel_bias, x.gyro_bias - y.gyro_bias}) {
      // A NaN difference must not pass as zero.
      if (!(std::abs(difference) <= largest)) {
        largest = std::isnan(difference) ? kInfinity : std::abs(difference);
      }
    }
  }
  return largest;
}

}  // namespace sensor_fusion::eigen_ekf

#endif  // SENSOR_FUSION_BENCHMARKS_EIGEN_EKF_H_
