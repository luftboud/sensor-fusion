// Checks that the covariance of the EKF is honest, and that the drive carries
// enough information to estimate the IMU biases:
//
//   - NEES, the normalised estimation error squared e^T P^-1 e, averaged over
//     many seeds, lies inside its chi-square bounds. The filter is neither
//     overconfident nor overcautious.
//   - Observability: from a prior so wide that it says nothing, the fixes of
//     DemoDrive pin down all six states before the outage. A parked car is
//     the control: there the gyroscope bias stays unknown.
//
// See docs/ekf-model.md.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/ekf/state.h"
#include "sensor_fusion/sim/synthetic_drive.h"

namespace {

using sensor_fusion::DemoDrive;
using sensor_fusion::DriveSegment;
using sensor_fusion::EkfConfig;
using sensor_fusion::EkfEstimate;
using sensor_fusion::GenerateScenario;
using sensor_fusion::Scenario;
using sensor_fusion::State2d;
using sensor_fusion::SyntheticConfig;
using sensor_fusion::internal::GaussianNoise;
using sensor_fusion::internal::kAccelBias;
using sensor_fusion::internal::kGyroBias;
using sensor_fusion::internal::kPlanarStateSize;
using sensor_fusion::internal::PlanarEkf;

int failure_count = 0;

bool Check(bool ok, const char* text, int line) {
  if (!ok) {
    std::cerr << "line " << line << ": " << text << '\n';
    ++failure_count;
  }
  return ok;
}

#define CHECK(condition) \
  Check(static_cast<bool>(condition), #condition, __LINE__)

using StateVector = std::array<double, kPlanarStateSize>;

Scenario MakeScenario(const std::vector<DriveSegment>& drive,
                      const SyntheticConfig& config) {
  auto scenario = GenerateScenario(drive, config);
  if (!scenario) {
    throw std::runtime_error("Could not generate the synthetic drive");
  }
  return *scenario;
}

// Runs the filter over the scenario and calls visit(i) after IMU step i. The
// fixes of these drives fall on IMU timestamps.
template <typename Visit>
void RunSteps(PlanarEkf& filter, const Scenario& scenario, Visit visit) {
  std::size_t next_fix = 0;
  for (std::size_t i = 1; i < scenario.imu.size(); ++i) {
    const double t = scenario.imu[i].t;
    filter.Predict(scenario.imu[i - 1], t - scenario.imu[i - 1].t);
    if (next_fix < scenario.gnss.size() &&
        std::abs(scenario.gnss[next_fix].t - t) < 1e-6) {
      filter.Update(scenario.gnss[next_fix++]);
    }
    visit(i);
  }
  CHECK(next_fix == scenario.gnss.size());
}

// e^T P^-1 e through the Cholesky factor of P: solve C y = e, return |y|^2.
double Nees(const PlanarEkf& filter, const StateVector& error) {
  std::array<StateVector, kPlanarStateSize> factor = {};
  StateVector solved = {};
  double sum = 0.0;
  for (std::size_t row = 0; row < kPlanarStateSize; ++row) {
    for (std::size_t col = 0; col <= row; ++col) {
      double value = filter.Covariance(row, col);
      for (std::size_t k = 0; k < col; ++k) {
        value -= factor[row][k] * factor[col][k];
      }
      factor[row][col] =
          row == col ? std::sqrt(value) : value / factor[col][col];
    }
    double value = error[row];
    for (std::size_t k = 0; k < row; ++k) {
      value -= factor[row][k] * solved[k];
    }
    solved[row] = value / factor[row][row];
    sum += solved[row] * solved[row];
  }
  return sum;
}

// One Monte Carlo drive per seed. The NEES has a chi-square distribution only
// when the truth is a draw from the prior, so the start error and the biases
// are drawn from the deviations of EkfConfig. SyntheticConfig keeps one fixed
// bias for every seed, which would not be such a draw.
//
// kNotOverconfident checks the upper bound only. It is for a filter that
// allows for a bias random walk the synthetic IMU does not have.
enum class NeesBounds : std::uint8_t { kBoth, kNotOverconfident };

void TestNeesIsConsistent(const EkfConfig& prior, NeesBounds bounds) {
  constexpr std::size_t kSeeds = 200;
  constexpr std::uint32_t kPriorStream = 3;  // 1 and 2 are the sensors.
  // Before, at the end of and after the outage of 25 to 40 s.
  constexpr std::array<std::size_t, 4> kSteps{1000, 2400, 3900, 6000};
  std::array<double, kSteps.size()> sums = {};

  for (std::size_t seed = 1; seed <= kSeeds; ++seed) {
    GaussianNoise draw(seed, kPriorStream);
    SyntheticConfig sensor;
    sensor.seed = seed;
    sensor.accel_bias = draw.Next(prior.initial_accel_bias_std);
    sensor.gyro_bias = draw.Next(prior.initial_gyro_bias_std);
    const Scenario scenario = MakeScenario(DemoDrive(), sensor);

    EkfConfig config = prior;
    const State2d start = scenario.reference.front().state;
    config.initial_state = {
        .east = start.east + draw.Next(prior.initial_position_std),
        .north = start.north + draw.Next(prior.initial_position_std),
        .yaw = start.yaw + draw.Next(prior.initial_yaw_std),
        .v = start.v + draw.Next(prior.initial_speed_std),
    };
    PlanarEkf filter(config);
    RunSteps(filter, scenario, [&](std::size_t i) {
      for (std::size_t k = 0; k < kSteps.size(); ++k) {
        if (i != kSteps[k]) {
          continue;
        }
        const EkfEstimate estimate = filter.Estimate(scenario.imu[i].t, false);
        const State2d& truth = scenario.reference[i].state;
        sums[k] += Nees(filter, {estimate.state.east - truth.east,
                                 estimate.state.north - truth.north,
                                 estimate.state.yaw - truth.yaw,
                                 estimate.state.v - truth.v,
                                 estimate.accel_bias - sensor.accel_bias,
                                 estimate.gyro_bias - sensor.gyro_bias});
      }
    });
  }

  // The sum over the seeds is chi-square with 6 * kSeeds degrees of freedom,
  // close to normal. 3.3 deviations hold 99.9% of it.
  constexpr auto kStates = static_cast<double>(kPlanarStateSize);
  const double margin =
      3.3 * std::sqrt(2.0 * kStates / static_cast<double>(kSeeds));
  for (std::size_t k = 0; k < kSteps.size(); ++k) {
    const double average = sums[k] / static_cast<double>(kSeeds);
    std::cout << "NEES at " << static_cast<double>(kSteps[k]) / 100.0
              << " s: " << average << ", expected " << kStates << " +- "
              << margin << '\n';
    CHECK(average < kStates + margin);
    if (bounds == NeesBounds::kBoth) {
      CHECK(average > kStates - margin);
    }
  }
}

// Standard deviations of the six states after the drive, from a prior that is
// kDiffuse times wider than the default. Without sensor errors the filter
// linearises at the truth, and without a bias random walk its covariance is
// then the Cramer-Rao bound of the drive.
constexpr double kDiffuse = 1e3;

EkfConfig DiffusePrior() {
  EkfConfig config;
  config.initial_accel_bias_std *= kDiffuse;
  config.initial_gyro_bias_std *= kDiffuse;
  config.accel_bias_walk = 0.0;
  config.gyro_bias_walk = 0.0;
  return config;
}

StateVector BoundAfter(const std::vector<DriveSegment>& drive,
                       std::size_t step) {
  const SyntheticConfig exact{
      .outage_duration = 0.0,
      .accel_noise = 0.0,
      .accel_bias = 0.0,
      .gyro_noise = 0.0,
      .gyro_bias = 0.0,
      .gnss_noise = 0.0,
  };
  PlanarEkf filter(DiffusePrior());
  StateVector deviations = {};
  RunSteps(filter, MakeScenario(drive, exact), [&](std::size_t i) {
    if (i == step) {
      for (std::size_t k = 0; k < deviations.size(); ++k) {
        deviations[k] = std::sqrt(filter.Covariance(k, k));
      }
    }
  });
  return deviations;
}

void TestBiasesAreObservable() {
  constexpr std::size_t kOutageStart = 2500;  // IMU step at 25 s.
  const EkfConfig prior = DiffusePrior();
  const StateVector demo = BoundAfter(DemoDrive(), kOutageStart);
  std::cout << "Cramer-Rao bound at 25 s of DemoDrive: accelerometer bias "
            << demo[kAccelBias] << " m/s^2, gyroscope bias "
            << demo[kGyroBias] << " rad/s\n";
  // The fixes alone determine both biases to about the size they have.
  CHECK(demo[kAccelBias] < 2.0 * SyntheticConfig{}.accel_bias);
  CHECK(demo[kGyroBias] < 2.0 * SyntheticConfig{}.gyro_bias);

  // Control: a parked car. Its position does not depend on the heading, so
  // no fix says anything about the gyroscope bias.
  const StateVector parked = BoundAfter(
      {{.duration = 25.0, .accel = 0.0, .yaw_rate = 0.0}}, kOutageStart);
  CHECK(parked[kAccelBias] < 2.0 * SyntheticConfig{}.accel_bias);
  CHECK(parked[kGyroBias] > 0.99 * prior.initial_gyro_bias_std);
}

}  // namespace

int main() {
  TestNeesIsConsistent({}, NeesBounds::kBoth);

  // The start that accuracy.cpp declares: exact, and known to be exact.
  EkfConfig known_start;
  known_start.initial_position_std = 0.0;
  known_start.initial_yaw_std = 0.0;
  known_start.initial_speed_std = 0.0;
  TestNeesIsConsistent(known_start, NeesBounds::kNotOverconfident);
  // The biases are then known so well that the random walk shows in the
  // covariance. Without it the model is the synthetic IMU, and both bounds
  // have to hold.
  known_start.accel_bias_walk = 0.0;
  known_start.gyro_bias_walk = 0.0;
  TestNeesIsConsistent(known_start, NeesBounds::kBoth);

  TestBiasesAreObservable();
  return failure_count == 0 ? 0 : 1;
}
