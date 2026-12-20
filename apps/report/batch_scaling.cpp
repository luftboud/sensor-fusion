// Measures strong scaling of RunEkfBatch on a fixed set of synthetic drives,
// and the hardware ceiling of criterion 5: each core class alone, pinned with
// CPU affinity where the system has it. See docs/batch-scaling.md.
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
#include <iterator>
#include <limits>
#include <optional>
#include <ostream>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cpu_affinity.h"
#include "cpu_load.h"
#include "machine_info.h"
#include "scaling_ceiling.h"
#include "sensor_fusion/ekf/ekf_batch.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/sim/synthetic_drive.h"

#ifdef _WIN32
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
// The batch has at least kMinDrives drives and kDrivesPerCpu per usable CPU,
// so that the last drives, which leave other workers idle, are a small part
// of the run at every worker count.
constexpr std::size_t kMinDrives = 128;
constexpr std::size_t kDrivesPerCpu = 16;
constexpr std::size_t kRepeats = 9;
// Background load is sampled over this window before and after the runs.
constexpr std::chrono::milliseconds kLoadWindow{1000};
// Warn when other processes keep at least this many CPUs busy. Half a CPU
// already slows the run that uses every CPU, whatever the CPU count.
constexpr double kLoadLimitCpus = 0.5;
// Drives per run when one core class is measured alone. A rate needs no more.
constexpr std::size_t kCeilingDrives = 32;

struct Load {
  std::optional<double> before_busy_cpus;
  std::optional<double> after_busy_cpus;
  bool warning = false;
};

struct Timing {
  double seconds = 0.0;
  std::optional<double> busy_workers;
};

// One core class measured alone. Rates are drives per second relative to the
// baseline, one worker with no restriction.
struct ClassMeasurement {
  ClassRate rate;
  std::size_t cores = 0;  // usable physical cores
  std::size_t cpus = 0;   // usable logical CPUs
  int solo_cpu = -1;
  double solo_seconds = 0.0;
  double solo_rate = 0.0;      // as measured, before the cap
  std::vector<int> pair_cpus;  // the CPUs of one core; empty without SMT
  std::optional<double> pair_seconds;
};

struct Ceiling {
  std::vector<ClassMeasurement> classes;
  // Why there is no ceiling. Empty when it was measured.
  std::string reason;
  std::size_t drives = 0;
};

// User plus system CPU time of the whole process, summed over all its
// threads, joined ones included, in seconds. nullopt when the platform gives
// none. std::clock is not used: on Windows it returns wall time since the
// process started. Windows charges thread time in scheduler ticks (about
// 15.6 ms), so short runs there read coarser than on macOS and Linux.
std::optional<double> ProcessCpuSeconds() {
#ifdef _WIN32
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
           (static_cast<double>(time.tv_usec) * kSecondsPerMicrosecond);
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

// The usable CPUs of one class, core by core. cores stays 0 when none is usable.
ClassMeasurement UsableCpus(const CoreClass& group, const std::set<int>& usable) {
  ClassMeasurement measured;
  measured.rate.kind = group.kind;
  for (const std::vector<int>& core : group.cores) {
    std::vector<int> cpus;
    std::ranges::copy_if(core, std::back_inserter(cpus),
                         [&usable](int cpu) { return usable.contains(cpu); });
    if (cpus.empty()) {
      continue;
    }
    measured.rate.core_cpus.push_back(cpus.size());
    ++measured.cores;
    measured.cpus += cpus.size();
    if (measured.solo_cpu < 0) {
      measured.solo_cpu = cpus.front();
    }
    if (measured.pair_cpus.empty() && cpus.size() > 1) {
      measured.pair_cpus = cpus;
    }
  }
  return measured;
}

// Times one worker on solo_cpu and, with SMT, one worker per CPU of pair_cpus.
// Returns why it failed, or an empty string.
std::string TimeClass(ClassMeasurement& measured, std::span<const Scenario> drives,
                      double baseline_rate, bool fastest) {
  const auto rate = [&](double seconds) {
    return static_cast<double>(drives.size()) / seconds / baseline_rate;
  };
  {
    const std::array solo{measured.solo_cpu};
    const ScopedCpuAffinity pinned(solo);
    if (!pinned.ok()) {
      return "cannot restrict the process to CPU " + std::to_string(measured.solo_cpu);
    }
    measured.solo_seconds = MeasureMedian(drives, 1).seconds;
  }
  measured.solo_rate = rate(measured.solo_seconds);
  measured.rate.core_rate = fastest ? 1.0 : std::min(1.0, measured.solo_rate);
  if (measured.pair_cpus.empty()) {
    return {};
  }
  const ScopedCpuAffinity pinned(measured.pair_cpus);
  if (!pinned.ok()) {
    return "cannot restrict the process to the CPUs of one core";
  }
  measured.pair_seconds = MeasureMedian(drives, measured.pair_cpus.size()).seconds;
  const double added = rate(*measured.pair_seconds) - measured.solo_rate;
  measured.rate.sibling_rate = std::clamp(
      added / static_cast<double>(measured.pair_cpus.size() - 1), 0.0, 1.0);
  return {};
}

// Why the ceiling cannot be measured on this machine, or an empty string.
std::string CeilingUnavailable(const MachineInfo& machine,
                               const std::optional<std::vector<int>>& allowed) {
  if (!kCpuAffinitySupported) {
    return machine.os == "macos"
               ? "ceiling needs CPU affinity, not available on macOS"
               : "ceiling needs CPU affinity, not available on this system";
  }
  if (!allowed.has_value() || allowed->empty()) {
    return "cannot read the CPU affinity of this process";
  }
  const bool numbered =
      !machine.core_classes.empty() &&
      std::ranges::all_of(machine.core_classes, [](const CoreClass& group) {
        return !group.cores.empty();
      });
  if (!numbered) {
    return "ceiling needs the CPU numbers of each core, unknown on this system";
  }
  return {};
}

// Measures every core class alone: one worker pinned to one of its CPUs, and,
// with SMT, one worker per CPU of a single core. The fastest class counts as
// exactly the baseline, which is one unrestricted worker and so already runs
// on the fastest CPU; the others are capped at it. Every CPU rate is then at
// most 1, so the ceiling never exceeds the worker count.
Ceiling MeasureCeiling(const MachineInfo& machine, std::span<const Scenario> drives,
                       double baseline_rate) {
  Ceiling ceiling;
  const std::span<const Scenario> subset =
      drives.first(std::min(kCeilingDrives, drives.size()));
  ceiling.drives = subset.size();
  const auto allowed = AllowedCpus();
  ceiling.reason = CeilingUnavailable(machine, allowed);
  if (!ceiling.reason.empty() || !allowed.has_value()) {
    return ceiling;
  }
  const std::set<int> usable(allowed->begin(), allowed->end());
  for (const CoreClass& group : machine.core_classes) {
    ClassMeasurement measured = UsableCpus(group, usable);
    if (measured.cores == 0) {
      continue;  // No CPU of this class is usable.
    }
    ceiling.reason = TimeClass(measured, subset, baseline_rate, ceiling.classes.empty());
    if (!ceiling.reason.empty()) {
      ceiling.classes.clear();
      return ceiling;
    }
    ceiling.classes.push_back(std::move(measured));
  }
  if (ceiling.classes.empty()) {
    ceiling.reason = "no core class has a usable CPU";
  }
  return ceiling;
}

std::vector<ClassRate> CeilingRates(const Ceiling& ceiling) {
  std::vector<ClassRate> rates;
  rates.reserve(ceiling.classes.size());
  for (const ClassMeasurement& measured : ceiling.classes) {
    rates.push_back(measured.rate);
  }
  return rates;
}

// Writes text as a JSON string literal.
void WriteJsonString(std::ostream& out, std::string_view text) {
  out << '"';
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      out << '\\' << c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      out << R"(\u)" << std::hex << std::setw(4) << std::setfill('0')
          << static_cast<int>(c) << std::dec << std::setfill(' ');
    } else {
      out << c;
    }
  }
  out << '"';
}

void WriteOptional(std::ostream& out, const std::optional<double>& value) {
  if (value.has_value()) {
    out << *value;
  } else {
    out << "null";
  }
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
        << ", \"logical\": " << group.logical << ", \"max_mhz\": ";
    WriteOptional(out, group.max_mhz);
    out << "}";
  }
  out << (machine.core_classes.empty() ? "]\n  },\n" : "\n    ]\n  },\n");
}

void WriteCpuList(std::ostream& out, std::span<const int> cpus) {
  out << '[';
  for (std::size_t i = 0; i < cpus.size(); ++i) {
    out << (i == 0 ? "" : ", ") << cpus[i];
  }
  out << ']';
}

void WriteCeiling(std::ostream& out, const Ceiling& ceiling) {
  out << R"(  "ceiling": {"measured": )" << (ceiling.reason.empty() ? "true" : "false")
      << R"(, "reason": )";
  if (ceiling.reason.empty()) {
    out << "null";
  } else {
    WriteJsonString(out, ceiling.reason);
  }
  out << R"(, "drives": )" << ceiling.drives << R"(, "classes": [)";
  for (std::size_t i = 0; i < ceiling.classes.size(); ++i) {
    const ClassMeasurement& measured = ceiling.classes[i];
    out << (i == 0 ? "\n" : ",\n") << R"(    {"kind": )";
    WriteJsonString(out, measured.rate.kind);
    out << R"(, "cores": )" << measured.cores << R"(, "cpus": )" << measured.cpus
        << R"(, "solo_cpu": )" << measured.solo_cpu
        << R"(, "solo_seconds": )" << measured.solo_seconds
        << R"(, "solo_rate": )" << measured.solo_rate
        << R"(, "core_rate": )" << measured.rate.core_rate << R"(, "pair_cpus": )";
    WriteCpuList(out, measured.pair_cpus);
    out << R"(, "pair_seconds": )";
    WriteOptional(out, measured.pair_seconds);
    out << R"(, "sibling_rate": )" << measured.rate.sibling_rate << '}';
  }
  out << (ceiling.classes.empty() ? "]},\n" : "\n  ]},\n");
}

void WriteLoad(std::ostream& out, const Load& load) {
  out << R"(  "load": {"window_seconds": )"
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
  const std::size_t drive_count =
      std::max(kMinDrives, kDrivesPerCpu * machine.usable_cpus);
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

  const auto counts = ScalingWorkerCounts(machine);
  Load load;
  load.before_busy_cpus = SampleBusyCpus(machine.logical_cpus, kLoadWindow);
  WarnAboutLoad(load.before_busy_cpus, "before", machine.logical_cpus, load);
  std::vector<Timing> timings;
  timings.reserve(counts.size());
  for (const std::size_t workers : counts) {
    timings.push_back(MeasureMedian(drives, workers));
  }
  const double baseline_rate =
      static_cast<double>(drives.size()) / timings.front().seconds;
  const Ceiling ceiling = MeasureCeiling(machine, drives, baseline_rate);
  if (!ceiling.reason.empty()) {
    std::cerr << "batch_scaling: no hardware ceiling: " << ceiling.reason << '\n';
  }
  const std::vector<ClassRate> rates = CeilingRates(ceiling);
  load.after_busy_cpus = SampleBusyCpus(machine.logical_cpus, kLoadWindow);
  WarnAboutLoad(load.after_busy_cpus, "after", machine.logical_cpus, load);

  std::filesystem::create_directories(out_dir);
  const auto path = out_dir / "batch_scaling.json";
  std::ofstream json(path);
  json.exceptions(std::ios::failbit | std::ios::badbit);
  json << std::setprecision(std::numeric_limits<double>::max_digits10)
       << "{\n  \"schema\": 3,\n  \"producer\": \"batch_scaling\",\n";
  WriteMachine(json, machine);
  WriteLoad(json, load);
  WriteCeiling(json, ceiling);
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
    std::optional<double> ceiling_speedup;
    std::optional<double> ceiling_efficiency;
    if (ceiling.reason.empty()) {
      ceiling_speedup = CeilingSpeedup(rates, workers);
      ceiling_efficiency = speedup / *ceiling_speedup;
    }
    json << R"(, "ceiling_speedup": )";
    WriteOptional(json, ceiling_speedup);
    json << R"(, "ceiling_efficiency": )";
    WriteOptional(json, ceiling_efficiency);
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
