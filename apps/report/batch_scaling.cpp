// Measures strong scaling of RunEkfBatch on a fixed set of synthetic drives.
// Usage: batch_scaling [--out DIR]

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "sensor_fusion/ekf/ekf_batch.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/sim/synthetic_drive.h"

namespace sensor_fusion {
namespace {

constexpr std::string_view kUsage = "usage: batch_scaling [--out DIR]\n";
constexpr std::size_t kMinDrives = 128;
constexpr std::size_t kRepeats = 5;

struct Timing {
  double seconds = 0.0;
  std::optional<double> busy_workers;
};

Timing Measure(std::span<const Scenario> drives, std::size_t workers) {
  using Clock = std::chrono::steady_clock;
  const std::clock_t cpu_start = std::clock();
  const auto start = Clock::now();
  const auto trajectories = RunEkfBatch(drives, workers);
  const auto end = Clock::now();
  const std::clock_t cpu_end = std::clock();
  const double seconds = std::chrono::duration<double>(end - start).count();
  if (seconds <= 0.0) {
    throw std::runtime_error("cannot measure elapsed time");
  }
  Timing timing{.seconds = seconds, .busy_workers = std::nullopt};
  constexpr auto kClockFailure = static_cast<std::clock_t>(-1);
  if (cpu_start != kClockFailure && cpu_end != kClockFailure &&
      cpu_end >= cpu_start) {
    const auto cpu_ticks =
        static_cast<double>(cpu_end) - static_cast<double>(cpu_start);
    timing.busy_workers = cpu_ticks / (CLOCKS_PER_SEC * seconds);
  }
  return timing;
}

Timing MeasureMedian(std::span<const Scenario> drives, std::size_t workers) {
  Measure(drives, workers);  // Warm up with the same workload.
  std::array<Timing, kRepeats> samples;
  for (Timing& sample : samples) {
    sample = Measure(drives, workers);
  }
  std::ranges::sort(samples, {}, &Timing::seconds);
  return samples.at(samples.size() / 2);
}

std::vector<std::size_t> WorkerCounts(std::size_t available_workers) {
  std::vector<std::size_t> counts{1};
  while (counts.back() <= available_workers / 2) {
    counts.push_back(counts.back() * 2);
  }
  if (counts.back() != available_workers) {
    counts.push_back(available_workers);
  }
  return counts;
}

void Run(const std::filesystem::path& out_dir) {
  const std::size_t available_workers =
      std::max(1U, std::thread::hardware_concurrency());
  const std::size_t drive_count = std::max(kMinDrives, available_workers);
  const auto segments = DemoDrive();
  std::vector<Scenario> drives;
  drives.reserve(drive_count);
  for (std::size_t i = 0; i < drive_count; ++i) {
    auto drive = GenerateScenario(
        segments, SyntheticConfig{.seed = static_cast<std::uint64_t>(i) + 1});
    if (!drive.has_value()) {
      throw std::runtime_error("cannot generate the synthetic drive");
    }
    drives.push_back(std::move(*drive));
  }

  const auto counts = WorkerCounts(available_workers);
  std::vector<Timing> timings;
  timings.reserve(counts.size());
  for (const std::size_t workers : counts) {
    timings.push_back(MeasureMedian(drives, workers));
  }

  std::filesystem::create_directories(out_dir);
  const auto path = out_dir / "batch_scaling.json";
  std::ofstream json(path);
  json.exceptions(std::ios::failbit | std::ios::badbit);
  json << std::setprecision(std::numeric_limits<double>::max_digits10)
       << "{\n  \"schema\": 1,\n  \"producer\": \"batch_scaling\",\n"
       << "  \"available_workers\": " << available_workers << ",\n"
       << "  \"drives\": " << drive_count << ",\n"
       << "  \"imu_steps_per_drive\": " << drives.front().imu.size() << ",\n"
       << "  \"repeats\": " << kRepeats << ",\n  \"runs\": [\n";

  for (std::size_t i = 0; i < counts.size(); ++i) {
    const std::size_t workers = counts[i];
    const Timing& timing = timings[i];
    const double speedup = timings.front().seconds / timing.seconds;
    const double efficiency = speedup / static_cast<double>(workers);
    json << "    {\"workers\": " << workers << ", \"seconds\": " << timing.seconds
         << ", \"speedup\": " << speedup << ", \"efficiency\": " << efficiency
         << ", \"busy_workers\": ";
    if (timing.busy_workers.has_value()) {
      json << *timing.busy_workers;
    } else {
      json << "null";
    }
    json << (workers == counts.back() ? "}\n" : "},\n");
  }
  json << "  ]\n}\n";
  json.close();
  std::cerr << "batch_scaling: wrote " << path << '\n';
}

int Main(std::span<char* const> args) {
  if (args.size() == 2 &&
      (std::string_view(args[1]) == "--help" || std::string_view(args[1]) == "-h")) {
    std::cout << kUsage;
    return 0;
  }
  if (args.size() == 1) {
    Run("build/report/batch_scaling");
  } else if (args.size() == 3 && std::string_view(args[1]) == "--out" &&
             !std::string_view(args[2]).empty()) {
    Run(args[2]);
  } else {
    std::cerr << kUsage;
    return 2;
  }
  return 0;
}

}  // namespace
}  // namespace sensor_fusion

int main(int argc, char** argv) {
  try {
    return sensor_fusion::Main(
        std::span<char* const>(argv, static_cast<std::size_t>(argc)));
  } catch (const std::exception& error) {
    std::cerr << "batch_scaling: " << error.what() << '\n';
    return 1;
  }
}
