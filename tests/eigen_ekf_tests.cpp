// Checks that the filter on Eigen matrices (benchmarks/eigen_ekf.h) is the
// same filter as RunEkf(): the speed comparison of criterion 5 means nothing
// otherwise. Built only when CMake finds Eigen.

#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "eigen_ekf.h"
#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/ekf/targets.h"
#include "sensor_fusion/sim/synthetic_drive.h"

namespace {

using sensor_fusion::DemoDrive;
using sensor_fusion::EkfConfig;
using sensor_fusion::EkfEstimate;
using sensor_fusion::GenerateScenario;
using sensor_fusion::GnssFix;
using sensor_fusion::kCriterion5MaxEigenDifference;
using sensor_fusion::PlanarImu;
using sensor_fusion::RunEkf;
using sensor_fusion::SyntheticConfig;
using sensor_fusion::eigen_ekf::MaxDifference;
using sensor_fusion::eigen_ekf::RunEkfEigen;
using sensor_fusion::eigen_ekf::RunEkfEigenDynamic;

int failure_count = 0;

void Check(bool ok, const char* text, int line) {
  if (!ok) {
    std::cerr << "line " << line << ": " << text << '\n';
    ++failure_count;
  }
}

#define CHECK(condition) \
  Check(static_cast<bool>(condition), #condition, __LINE__)

// Both Eigen filters follow RunEkf() on drives with and without the outage,
// and the comparison is not empty.
void TestAgreesWithStaticFilter() {
  for (std::uint64_t seed = 1; seed <= 10; ++seed) {
    for (const double outage : {0.0, 15.0}) {
      SyntheticConfig sensor;
      sensor.seed = seed;
      sensor.outage_duration = outage;
      const auto drive = GenerateScenario(DemoDrive(), sensor);
      CHECK(drive.has_value());
      if (!drive.has_value()) {
        return;
      }
      EkfConfig config;
      config.initial_state = drive->reference.front().state;
      const std::vector<EkfEstimate> ours = RunEkf(drive->imu, drive->gnss, config);
      CHECK(ours.size() == drive->imu.size());
      CHECK(MaxDifference(ours, RunEkfEigen(drive->imu, drive->gnss, config)) <=
            kCriterion5MaxEigenDifference);
      CHECK(MaxDifference(ours, RunEkfEigenDynamic(drive->imu, drive->gnss,
                                                    config)) <=
            kCriterion5MaxEigenDifference);
    }
  }
}

// MaxDifference() must not report agreement for runs that differ.
void TestMaxDifferenceSeesDifferences() {
  const std::vector<EkfEstimate> base = {
      {.t = 0.0, .state = {}, .std_east = 1.0, .std_north = 1.0}};
  CHECK(MaxDifference(base, base) == 0.0);
  CHECK(MaxDifference(base, {}) > 1.0);

  std::vector<EkfEstimate> other = base;
  other[0].gyro_bias = 1e-6;
  CHECK(MaxDifference(base, other) == 1e-6);
  other = base;
  other[0].updated = true;
  CHECK(MaxDifference(base, other) > 1.0);
  other = base;
  other[0].state.v = std::numeric_limits<double>::quiet_NaN();
  CHECK(MaxDifference(base, other) > 1.0);
}

bool Throws(const auto& run) {
  try {
    run();
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}

// The configuration and the series are validated as RunEkf() does.
void TestRejectsWhatRunEkfRejects() {
  EkfConfig negative;
  negative.gnss_position_std = -1.0;
  const std::vector<PlanarImu> imu = {{.t = 0.0}, {.t = 0.0}};
  const std::vector<GnssFix> none;
  CHECK(Throws([&] { RunEkfEigen({}, none, negative); }));
  CHECK(Throws([&] { RunEkfEigenDynamic({}, none, negative); }));
  CHECK(Throws([&] { RunEkfEigen(imu, none); }));
  CHECK(Throws([&] { RunEkfEigenDynamic(imu, none); }));
  CHECK(RunEkfEigen({}, none).empty());
}

}  // namespace

int main() {
  try {
    TestAgreesWithStaticFilter();
    TestMaxDifferenceSeesDifferences();
    TestRejectsWhatRunEkfRejects();
  } catch (const std::exception& error) {
    std::cerr << "unexpected exception: " << error.what() << '\n';
    return 1;
  }
  return failure_count == 0 ? 0 : 1;
}
