// Measures strong scaling of RunEkfBatch on a fixed set of synthetic drives.
// Usage: batch_scaling [--out DIR]

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <ostream>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "cpu_load.h"
#include "machine_info.h"
#include "sensor_fusion/ekf/ekf_batch.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/sim/synthetic_drive.h"

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#elif defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#include <sys/time.h>
#endif

namespace sensor_fusion {
namespace {

constexpr std::string_view kUsage = "usage: batch_scaling [--out DIR]\n";
constexpr std::size_t kMinDrives = 128;
constexpr std::size_t kRepeats = 9;
// Background load is sampled over this window before and after the runs.
constexpr std::chrono::milliseconds kLoadWindow{1000};
// Warn when other processes keep at least this many CPUs busy. Half a CPU
// already slows the run that uses every CPU, whatever the CPU count.
constexpr double kLoadLimitCpus = 0.5;

struct Load {
  std::optional<double> before_busy_cpus;
  std::optional<double> after_busy_cpus;
  bool warning = false;
};

struct Timing {
  double seconds = 0.0;
  std::optional<double> busy_workers;
};

// User plus system CPU time of the whole process, summed over all its
// threads, joined ones included, in seconds. nullopt when the platform gives
// none. std::clock is not used: on Windows it returns wall time since the
// process started. Windows charges thread time in scheduler ticks (about
// 15.6 ms), so short runs there read coarser than on macOS and Linux.
std::optional<double> ProcessCpuSeconds() {
#if defined(_WIN32)
  FILETIME creation{};
  FILETIME exit{};
  FILETIME kernel{};
  FILETIME user{};
  if (GetProcessTimes(GetCurrentProcess(), &creation, &exit, &kernel, &user) ==
      0) {
    return std::nullopt;
  }
  const auto ticks = [](const FILETIME& time) {
    return (static_cast<std::uint64_t>(time.dwHighDateTime) << 32U) |
           time.dwLowDateTime;
  };
  constexpr double kSecondsPerTick = 1e-7;  // FILETIME counts 100 ns.
  return static_cast<double>(ticks(kernel) + ticks(user)) * kSecondsPerTick;
#elif defined(__unix__) || defined(__APPLE__)
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0) {
    return std::nullopt;
  }
  const auto seconds = [](const timeval& time) {
    constexpr double kSecondsPerMicrosecond = 1e-6;
    return static_cast<double>(time.tv_sec) +
           static_cast<double>(time.tv_usec) * kSecondsPerMicrosecond;
  };
  return seconds(usage.ru_utime) + seconds(usage.ru_stime);
#else
  return std::nullopt;
#endif
}

Timing Measure(std::span<const Scenario> drives, std::size_t workers) {
  using Clock = std::chrono::steady_clock;
  const std::optional<double> cpu_start = ProcessCpuSeconds();
  const auto start = Clock::now();
  const auto trajectories = RunEkfBatch(drives, workers);
  const auto end = Clock::now();
  const std::optional<double> cpu_end = ProcessCpuSeconds();
  const double seconds = std::chrono::duration<double>(end - start).count();
  if (seconds <= 0.0) {
    throw std::runtime_error("cannot measure elapsed time");
  }
  Timing timing{.seconds = seconds, .busy_workers = std::nullopt};
  if (cpu_start.has_value() && cpu_end.has_value() && *cpu_end >= *cpu_start) {
    timing.busy_workers = (*cpu_end - *cpu_start) / seconds;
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

// Powers of two up to the usable CPU count, plus the boundaries between core
// kinds: the fastest class's physical cores, all physical cores, all logical
// CPUs and the usable CPUs. Efficiency usually drops at one of these.
std::vector<std::size_t> WorkerCounts(const MachineInfo& machine) {
  const std::size_t usable = machine.usable_cpus;
  std::set<std::size_t> counts{1, usable};
  for (std::size_t count = 2; count < usable; count *= 2) {
    counts.insert(count);
  }
  std::size_t physical = 0;
  for (const CoreClass& group : machine.core_classes) {
    physical += group.physical;
  }
  if (!machine.core_classes.empty()) {
    counts.insert(machine.core_classes.front().physical);
    counts.insert(physical);
  }
  counts.insert(machine.logical_cpus);
  std::erase_if(counts, [usable](std::size_t count) {
    return count == 0 || count > usable;
  });
  return {counts.begin(), counts.end()};
}

// Writes text as a JSON string literal.
void WriteJsonString(std::ostream& out, std::string_view text) {
  out << '"';
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      out << '\\' << c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
          << static_cast<int>(c) << std::dec << std::setfill(' ');
    } else {
      out << c;
    }
  }
  out << '"';
}

void WriteMachine(std::ostream& out, const MachineInfo& machine) {
  out << "  \"machine\": {\n    \"os\": ";
  WriteJsonString(out, machine.os);
  out << ",\n    \"arch\": ";
  WriteJsonString(out, machine.arch);
  out << ",\n    \"cpu_model\": ";
  if (machine.cpu_model.has_value()) {
    WriteJsonString(out, *machine.cpu_model);
  } else {
    out << "null";
  }
  out << ",\n    \"logical_cpus\": " << machine.logical_cpus
      << ",\n    \"usable_cpus\": " << machine.usable_cpus
      << ",\n    \"smt\": ";
  if (machine.smt.has_value()) {
    out << (*machine.smt ? "true" : "false");
  } else {
    out << "null";
  }
  out << ",\n    \"core_classes\": [";
  for (std::size_t i = 0; i < machine.core_classes.size(); ++i) {
    const CoreClass& group = machine.core_classes[i];
    out << (i == 0 ? "\n" : ",\n") << "      {\"kind\": ";
    WriteJsonString(out, group.kind);
    out << ", \"physical\": " << group.physical
        << ", \"logical\": " << group.logical << "}";
  }
  out << (machine.core_classes.empty() ? "]\n  },\n" : "\n    ]\n  },\n");
}

void WriteOptional(std::ostream& out, const std::optional<double>& value) {
  if (value.has_value()) {
    out << *value;
  } else {
    out << "null";
  }
}

void WriteLoad(std::ostream& out, const Load& load) {
  out << "  \"load\": {\"window_seconds\": "
      << std::chrono::duration<double>(kLoadWindow).count()
      << ", \"limit_busy_cpus\": " << kLoadLimitCpus
      << ", \"before_busy_cpus\": ";
  WriteOptional(out, load.before_busy_cpus);
  out << ", \"after_busy_cpus\": ";
  WriteOptional(out, load.after_busy_cpus);
  out << ", \"warning\": " << (load.warning ? "true" : "false") << "},\n";
}

// Sets load.warning and prints a warning when the sample reaches the limit.
void WarnAboutLoad(const std::optional<double>& busy_cpus, std::string_view when,
                   std::size_t cpu_count, Load& load) {
  if (!busy_cpus.has_value()) {
    std::cerr << "batch_scaling: cannot sample cpu load " << when << " the runs\n";
    return;
  }
  if (*busy_cpus < kLoadLimitCpus) {
    return;
  }
  load.warning = true;
  std::ostringstream message;
  message << std::fixed << std::setprecision(1)
          << "batch_scaling: warning: other processes kept " << *busy_cpus
          << " of " << cpu_count << " CPUs busy " << when << " the runs (limit "
          << kLoadLimitCpus << "); results at high worker counts may be low\n";
  std::cerr << message.str();
}

void Run(const std::filesystem::path& out_dir) {
  const MachineInfo machine = DetectMachine();
  const std::size_t drive_count = std::max(kMinDrives, machine.usable_cpus);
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

  const auto counts = WorkerCounts(machine);
  Load load;
  load.before_busy_cpus = SampleBusyCpus(machine.logical_cpus, kLoadWindow);
  WarnAboutLoad(load.before_busy_cpus, "before", machine.logical_cpus, load);
  std::vector<Timing> timings;
  timings.reserve(counts.size());
  for (const std::size_t workers : counts) {
    timings.push_back(MeasureMedian(drives, workers));
  }
  load.after_busy_cpus = SampleBusyCpus(machine.logical_cpus, kLoadWindow);
  WarnAboutLoad(load.after_busy_cpus, "after", machine.logical_cpus, load);

  std::filesystem::create_directories(out_dir);
  const auto path = out_dir / "batch_scaling.json";
  std::ofstream json(path);
  json.exceptions(std::ios::failbit | std::ios::badbit);
  json << std::setprecision(std::numeric_limits<double>::max_digits10)
       << "{\n  \"schema\": 2,\n  \"producer\": \"batch_scaling\",\n";
  WriteMachine(json, machine);
  WriteLoad(json, load);
  json << "  \"available_workers\": " << machine.usable_cpus << ",\n"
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
    WriteOptional(json, timing.busy_workers);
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
