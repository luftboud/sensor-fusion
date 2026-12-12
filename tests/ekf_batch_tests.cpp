#include <array>
#include <cstddef>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/ekf_batch.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/ekf/state.h"
#include "sensor_fusion/sim/synthetic_drive.h"

namespace {

using sensor_fusion::DriveSegment;
using sensor_fusion::EkfConfig;
using sensor_fusion::EkfEstimate;
using sensor_fusion::GenerateScenario;
using sensor_fusion::RunEkf;
using sensor_fusion::RunEkfBatch;
using sensor_fusion::Scenario;
using sensor_fusion::SyntheticConfig;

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

bool SameEstimate(const EkfEstimate& lhs, const EkfEstimate& rhs) {
  return lhs.t == rhs.t && lhs.state.east == rhs.state.east &&
         lhs.state.north == rhs.state.north && lhs.state.yaw == rhs.state.yaw &&
         lhs.state.v == rhs.state.v && lhs.std_east == rhs.std_east &&
         lhs.std_north == rhs.std_north && lhs.updated == rhs.updated;
}

void TestWorkerCounts() {
  std::array<Scenario, 5> drives;
  for (std::size_t i = 1; i < drives.size(); ++i) {
    const auto drive = GenerateScenario(
        {DriveSegment{.duration = 2.0 * static_cast<double>(i), .accel = 0.5}},
        SyntheticConfig{.seed = i});
    if (!CHECK(drive.has_value())) {
      return;
    }
    drives[i] = *drive;
  }
  const EkfConfig config{.initial_state = {.yaw = 0.2, .v = 1.0}};
  std::vector<std::vector<EkfEstimate>> expected;
  for (const Scenario& drive : drives) {
    expected.push_back(RunEkf(drive.imu, drive.gnss, config));
  }

  for (std::size_t workers = 1; workers <= drives.size() + 1; ++workers) {
    const auto results = RunEkfBatch(drives, workers, config);
    if (!CHECK(results.size() == expected.size())) {
      return;
    }
    for (std::size_t i = 0; i < results.size(); ++i) {
      if (!CHECK(results[i].size() == expected[i].size())) {
        continue;
      }
      for (std::size_t j = 0; j < results[i].size(); ++j) {
        CHECK(SameEstimate(results[i][j], expected[i][j]));
      }
    }
  }
}

template <typename Function>
bool ThrowsInvalidArgument(Function run) {
  try {
    run();
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}

void TestInvalidInputs() {
  CHECK(RunEkfBatch({}, 2).empty());
  CHECK(ThrowsInvalidArgument([] { RunEkfBatch({}, 0); }));

  const std::array drives = {
      Scenario{}, Scenario{.imu = {{}, {}}, .gnss = {}, .reference = {}}};
  CHECK(ThrowsInvalidArgument([&] { RunEkfBatch(drives, 1); }));
  CHECK(ThrowsInvalidArgument([&] { RunEkfBatch(drives, 2); }));
}

}  // namespace

int main() {
  TestWorkerCounts();
  TestInvalidInputs();
  return failure_count == 0 ? 0 : 1;
}
