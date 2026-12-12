#ifndef SENSOR_FUSION_EKF_EKF_BATCH_H_
#define SENSOR_FUSION_EKF_EKF_BATCH_H_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <span>
#include <stdexcept>
#include <thread>
#include <vector>

#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/ekf/state.h"

namespace sensor_fusion {

// Runs one independent EKF per drive, with a shared configuration. Results
// are in input order and reference tracks are ignored, as in RunEkf.
// worker_count includes the caller and is capped at the number of drives.
// Zero workers is invalid. If a drive fails, the first error in input order
// is rethrown on the caller after all workers have joined.
inline std::vector<std::vector<EkfEstimate>> RunEkfBatch(
    std::span<const Scenario> drives, std::size_t worker_count,
    const EkfConfig& config = {}) {
  if (worker_count == 0) {
    throw std::invalid_argument("RunEkfBatch needs at least one worker");
  }

  std::vector<std::vector<EkfEstimate>> results(drives.size());
  worker_count = std::min(worker_count, drives.size());
  if (worker_count <= 1) {
    for (std::size_t i = 0; i < drives.size(); ++i) {
      results[i] = RunEkf(drives[i].imu, drives[i].gnss, config);
    }
    return results;
  }

  // Drives may have different lengths. Claim a new drive as soon as the
  // previous one finishes. Each index has exactly one writer.
  std::atomic<std::size_t> next_drive{0};
  std::vector<std::exception_ptr> errors(drives.size());
  const auto run = [&] {
    while (true) {
      const std::size_t i = next_drive.fetch_add(1, std::memory_order_relaxed);
      if (i >= drives.size()) {
        return;
      }
      try {
        results[i] = RunEkf(drives[i].imu, drives[i].gnss, config);
      } catch (...) {
        errors[i] = std::current_exception();
      }
    }
  };

  {
    std::vector<std::jthread> workers;
    workers.reserve(worker_count - 1);
    for (std::size_t i = 1; i < worker_count; ++i) {
      workers.emplace_back(run);
    }
    run();
  }
  for (const std::exception_ptr& error : errors) {
    if (error) {
      std::rethrow_exception(error);
    }
  }
  return results;
}

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_EKF_EKF_BATCH_H_
