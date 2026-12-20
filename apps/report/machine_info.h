// Describes the CPU that batch_scaling runs on: operating system, ISA, model,
// core classes (performance, efficiency or uniform), SMT and the number of
// CPUs this process may use. macOS, Linux and Windows are detected; on other
// systems only the logical CPU count is known. On Linux and Windows the CPU
// numbers of every physical core are known too, so batch_scaling can measure
// each class alone. ScalingWorkerCounts picks the worker counts batch_scaling
// measures on that machine.

#ifndef SENSOR_FUSION_APPS_REPORT_MACHINE_INFO_H_
#define SENSOR_FUSION_APPS_REPORT_MACHINE_INFO_H_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(__APPLE__)
#include <sys/sysctl.h>
#include <sys/types.h>
#elif defined(__linux__)
#include <sched.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <tuple>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

#include <bit>
#include <map>
#endif

namespace sensor_fusion {

// Cores of one speed class. kind is "performance", "efficiency", "mid" (a
// class between the two, on CPUs with three) or "uniform" (all cores alike).
struct CoreClass {
  std::string kind;
  std::size_t physical = 0;
  std::size_t logical = 0;
  // Highest rated clock of any core in the class, in MHz: the single-core
  // turbo, not what all cores reach together. nullopt where the system does
  // not say: Apple silicon and Windows.
  std::optional<double> max_mhz;
  // The logical CPU numbers of each physical core, ascending, as the
  // operating system numbers them for affinity. Empty where they are unknown:
  // macOS, and Windows machines with more than 64 logical CPUs.
  std::vector<std::vector<int>> cores;
};

struct MachineInfo {
  std::string os;    // "macos", "linux", "windows" or "other"
  std::string arch;  // ISA of this build: "arm64", "x86_64" or "other"
  std::optional<std::string> cpu_model;
  std::size_t logical_cpus = 1;
  // CPUs this process may run on: affinity and, on Linux, the cgroup quota.
  std::size_t usable_cpus = 1;
  // Fastest class first. Empty when the topology is unknown.
  std::vector<CoreClass> core_classes;
  // True when some physical core runs more than one logical CPU.
  std::optional<bool> smt;
};

namespace machine_info_detail {

// Names classes ordered fastest first.
inline std::string ClassKind(std::size_t index, std::size_t count) {
  if (count == 1) {
    return "uniform";
  }
  if (index == 0) {
    return "performance";
  }
  return index + 1 == count ? "efficiency" : "mid";
}

inline std::string BuildArch() {
#if defined(__aarch64__) || defined(_M_ARM64)
  return "arm64";
#elif defined(__x86_64__) || defined(_M_X64)
  return "x86_64";
#else
  return "other";
#endif
}

inline std::size_t HardwareThreads() {
  return std::max(1U, std::thread::hardware_concurrency());
}

#if defined(__APPLE__)

// Reads an integer key, which sysctl stores as 32 or 64 bits.
inline std::optional<long long> SysctlInt(const std::string& name) {
  std::size_t size = 0;
  if (sysctlbyname(name.c_str(), nullptr, &size, nullptr, 0) != 0) {
    return std::nullopt;
  }
  if (size == sizeof(std::int32_t)) {
    std::int32_t value = 0;
    if (sysctlbyname(name.c_str(), &value, &size, nullptr, 0) != 0) {
      return std::nullopt;
    }
    return value;
  }
  if (size == sizeof(std::int64_t)) {
    std::int64_t value = 0;
    if (sysctlbyname(name.c_str(), &value, &size, nullptr, 0) != 0) {
      return std::nullopt;
    }
    return value;
  }
  return std::nullopt;
}

inline std::optional<std::string> SysctlString(const std::string& name) {
  std::size_t size = 0;
  if (sysctlbyname(name.c_str(), nullptr, &size, nullptr, 0) != 0 || size == 0) {
    return std::nullopt;
  }
  std::string value(size, '\0');
  if (sysctlbyname(name.c_str(), value.data(), &size, nullptr, 0) != 0) {
    return std::nullopt;
  }
  value.resize(std::min(value.size(), size));
  while (!value.empty() && value.back() == '\0') {
    value.pop_back();
  }
  return value;
}

inline std::size_t Positive(std::optional<long long> value, std::size_t fallback) {
  return value.has_value() && *value > 0 ? static_cast<std::size_t>(*value)
                                         : fallback;
}

inline void Detect(MachineInfo& info) {
  info.os = "macos";
  info.cpu_model = SysctlString("machdep.cpu.brand_string");
  info.logical_cpus = Positive(SysctlInt("hw.logicalcpu"), HardwareThreads());
  info.usable_cpus = info.logical_cpus;  // macOS has no affinity masks.

  // Apple silicon lists its core classes as perflevels, fastest first.
  // Intel Macs have no perflevels: one uniform class, possibly with SMT.
  const std::size_t levels = Positive(SysctlInt("hw.nperflevels"), 0);
  for (std::size_t i = 0; i < levels; ++i) {
    const std::string prefix = "hw.perflevel" + std::to_string(i) + ".";
    const std::size_t physical = Positive(SysctlInt(prefix + "physicalcpu"), 0);
    const std::size_t logical = Positive(SysctlInt(prefix + "logicalcpu"), 0);
    if (physical == 0 || logical == 0) {
      info.core_classes.clear();
      break;
    }
    info.core_classes.push_back(
        {ClassKind(i, levels), physical, logical, std::nullopt, {}});
  }
  if (info.core_classes.empty()) {
    const auto physical = SysctlInt("hw.physicalcpu");
    if (physical.has_value() && *physical > 0) {
      CoreClass group{"uniform", static_cast<std::size_t>(*physical),
                      info.logical_cpus, std::nullopt, {}};
      // Intel Macs report their rated maximum in Hz; Apple silicon does not.
      if (const auto hertz = SysctlInt("hw.cpufrequency_max");
          hertz.has_value() && *hertz > 0) {
        group.max_mhz = static_cast<double>(*hertz) / 1e6;
      }
      info.core_classes.push_back(group);
    }
  }
}

#elif defined(__linux__)

inline std::optional<std::string> ReadLine(const std::string& path) {
  std::ifstream file(path);
  std::string line;
  if (!file || !std::getline(file, line)) {
    return std::nullopt;
  }
  return line;
}

// Parses a kernel CPU list such as "0-3,8,10-11".
inline std::set<int> ParseCpuList(const std::string& text) {
  std::set<int> cpus;
  std::stringstream stream(text);
  std::string range;
  while (std::getline(stream, range, ',')) {
    if (range.empty() || range == "\n") {
      continue;
    }
    try {
      const std::size_t dash = range.find('-');
      const int first = std::stoi(range.substr(0, dash));
      const int last =
          dash == std::string::npos ? first : std::stoi(range.substr(dash + 1));
      for (int cpu = first; cpu <= last; ++cpu) {
        cpus.insert(cpu);
      }
    } catch (const std::exception&) {
      return {};
    }
  }
  return cpus;
}

inline std::optional<long long> ReadInt(const std::string& path) {
  const auto line = ReadLine(path);
  if (!line.has_value()) {
    return std::nullopt;
  }
  try {
    return std::stoll(*line);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

inline std::optional<std::string> CpuModel() {
  std::ifstream file("/proc/cpuinfo");
  std::string line;
  // x86 has "model name"; many arm64 kernels give only "Model" (boards).
  std::optional<std::string> board;
  while (std::getline(file, line)) {
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    std::string key = line.substr(0, colon);
    while (!key.empty() && (key.back() == ' ' || key.back() == '\t')) {
      key.pop_back();
    }
    std::string value = line.substr(colon + 1);
    value.erase(0, value.find_first_not_of(" \t"));
    if (key == "model name" && !value.empty()) {
      return value;
    }
    if (key == "Model" && !value.empty()) {
      board = value;
    }
  }
  return board;
}

// The cgroup v2 CPU quota in whole CPUs, rounded up, or nullopt if unlimited.
inline std::optional<std::size_t> CgroupCpuLimit() {
  const auto line = ReadLine("/sys/fs/cgroup/cpu.max");
  if (!line.has_value()) {
    return std::nullopt;
  }
  std::stringstream stream(*line);
  std::string quota;
  double period = 0.0;
  if (!(stream >> quota >> period) || quota == "max" || period <= 0.0) {
    return std::nullopt;
  }
  try {
    const double cpus = std::ceil(std::stod(quota) / period);
    return cpus >= 1.0 ? static_cast<std::size_t>(cpus) : 1;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

inline void Detect(MachineInfo& info) {
  info.os = "linux";
  info.cpu_model = CpuModel();
  const std::string root = "/sys/devices/system/cpu/";
  const auto online_line = ReadLine(root + "online");
  std::set<int> online =
      online_line.has_value() ? ParseCpuList(*online_line) : std::set<int>{};
  info.logical_cpus = online.empty() ? HardwareThreads() : online.size();

  info.usable_cpus = info.logical_cpus;
  cpu_set_t mask;
  CPU_ZERO(&mask);
  if (sched_getaffinity(0, sizeof(mask), &mask) == 0) {
    info.usable_cpus = static_cast<std::size_t>(CPU_COUNT(&mask));
  }
  if (const auto limit = CgroupCpuLimit(); limit.has_value()) {
    info.usable_cpus = std::min(info.usable_cpus, *limit);
  }
  info.usable_cpus = std::clamp<std::size_t>(info.usable_cpus, 1, info.logical_cpus);
  if (online.empty()) {
    return;
  }

  // Class rank per CPU, larger is faster. Intel hybrid CPUs list their P and E
  // cores under cpu_core and cpu_atom; arm64 big.LITTLE gives cpu_capacity.
  std::map<int, long long> rank;
  const auto core_line = ReadLine("/sys/devices/cpu_core/cpus");
  const auto atom_line = ReadLine("/sys/devices/cpu_atom/cpus");
  if (core_line.has_value() && atom_line.has_value()) {
    for (const int cpu : ParseCpuList(*core_line)) {
      rank[cpu] = 1;
    }
    for (const int cpu : ParseCpuList(*atom_line)) {
      rank[cpu] = 0;
    }
  } else {
    for (const int cpu : online) {
      const auto capacity =
          ReadInt(root + "cpu" + std::to_string(cpu) + "/cpu_capacity");
      rank[cpu] = capacity.value_or(0);
    }
  }

  // Physical core = (package, core_id). Collect the logical CPUs of each core;
  // online is ascending, so each list is too.
  using CoreKey = std::tuple<long long, long long, long long>;  // rank, package, core
  std::map<CoreKey, std::vector<int>> cores;
  std::map<long long, long long> max_khz;  // rank -> highest cpuinfo_max_freq
  for (const int cpu : online) {
    const std::string topology = root + "cpu" + std::to_string(cpu) + "/topology/";
    if (const auto khz =
            ReadInt(root + "cpu" + std::to_string(cpu) + "/cpufreq/cpuinfo_max_freq");
        khz.has_value() && *khz > 0 && rank.contains(cpu)) {
      max_khz[rank[cpu]] = std::max(max_khz[rank[cpu]], *khz);
    }
    const auto package = ReadInt(topology + "physical_package_id");
    const auto core = ReadInt(topology + "core_id");
    if (!package.has_value() || !core.has_value() || !rank.contains(cpu)) {
      return;  // Unknown topology: leave core_classes empty.
    }
    cores[{rank[cpu], *package, *core}].push_back(cpu);
  }

  std::map<long long, CoreClass, std::greater<>> classes;
  bool smt = false;
  for (const auto& [key, cpus] : cores) {
    CoreClass& group = classes[std::get<0>(key)];
    ++group.physical;
    group.logical += cpus.size();
    group.cores.push_back(cpus);
    smt = smt || cpus.size() > 1;
  }
  std::size_t index = 0;
  for (auto& [rank_value, group] : classes) {
    group.kind = ClassKind(index++, classes.size());
    if (const auto found = max_khz.find(rank_value); found != max_khz.end()) {
      group.max_mhz = static_cast<double>(found->second) / 1000.0;
    }
    info.core_classes.push_back(group);
  }
  info.smt = smt;
}

#elif defined(_WIN32)

inline std::optional<std::string> CpuModel() {
  char name[256] = {};
  DWORD size = sizeof(name);
  if (RegGetValueA(HKEY_LOCAL_MACHINE,
                   "HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0",
                   "ProcessorNameString", RRF_RT_REG_SZ, nullptr, name,
                   &size) != ERROR_SUCCESS) {
    return std::nullopt;
  }
  std::string model(name);
  model.erase(0, model.find_first_not_of(' '));
  while (!model.empty() && model.back() == ' ') {
    model.pop_back();
  }
  return model.empty() ? std::nullopt : std::optional<std::string>(model);
}

inline void Detect(MachineInfo& info) {
  info.os = "windows";
  info.cpu_model = CpuModel();
  info.logical_cpus = HardwareThreads();
  info.usable_cpus = info.logical_cpus;

  DWORD_PTR process_mask = 0;
  DWORD_PTR system_mask = 0;
  if (GetProcessAffinityMask(GetCurrentProcess(), &process_mask, &system_mask) != 0 &&
      process_mask != 0) {
    info.usable_cpus = static_cast<std::size_t>(
        std::popcount(static_cast<std::uint64_t>(process_mask)));
  }

  DWORD size = 0;
  GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &size);
  if (size == 0) {
    return;
  }
  std::vector<std::byte> buffer(size);
  auto* const first =
      reinterpret_cast<SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data());
  if (GetLogicalProcessorInformationEx(RelationProcessorCore, first, &size) == 0) {
    return;
  }

  // EfficiencyClass is larger for faster cores; it is 0 on CPUs with one class.
  std::map<int, CoreClass, std::greater<>> classes;
  std::size_t logical_total = 0;
  bool smt = false;
  // CPU numbers are only known for processor group 0, the first 64 CPUs.
  bool numbered = true;
  for (std::size_t offset = 0; offset < size;) {
    const auto* const entry =
        reinterpret_cast<const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(
            buffer.data() + offset);
    if (entry->Size == 0) {
      return;
    }
    if (entry->Relationship == RelationProcessorCore) {
      const PROCESSOR_RELATIONSHIP& core = entry->Processor;
      std::size_t logical = 0;
      for (WORD group = 0; group < core.GroupCount; ++group) {
        logical += static_cast<std::size_t>(
            std::popcount(static_cast<std::uint64_t>(core.GroupMask[group].Mask)));
      }
      std::vector<int> cpus;
      if (core.GroupCount == 1 && core.GroupMask[0].Group == 0) {
        const auto mask = static_cast<std::uint64_t>(core.GroupMask[0].Mask);
        for (int cpu = 0; cpu < 64; ++cpu) {
          if ((mask >> static_cast<unsigned>(cpu)) & 1U) {
            cpus.push_back(cpu);
          }
        }
      } else {
        numbered = false;
      }
      CoreClass& group = classes[core.EfficiencyClass];
      ++group.physical;
      group.logical += logical;
      group.cores.push_back(std::move(cpus));
      logical_total += logical;
      smt = smt || (core.Flags & LTP_PC_SMT) != 0;
    }
    offset += entry->Size;
  }
  if (logical_total == 0) {
    return;
  }
  info.logical_cpus = logical_total;
  info.usable_cpus = std::clamp<std::size_t>(info.usable_cpus, 1, logical_total);
  std::size_t index = 0;
  for (auto& [efficiency_class, group] : classes) {
    group.kind = ClassKind(index++, classes.size());
    if (!numbered) {
      group.cores.clear();
    }
    info.core_classes.push_back(group);
  }
  info.smt = smt;
}

#else

inline void Detect(MachineInfo& info) {
  info.os = "other";
  info.logical_cpus = HardwareThreads();
  info.usable_cpus = info.logical_cpus;
}

#endif

}  // namespace machine_info_detail

inline MachineInfo DetectMachine() {
  MachineInfo info;
  info.arch = machine_info_detail::BuildArch();
  machine_info_detail::Detect(info);
  info.logical_cpus = std::max<std::size_t>(info.logical_cpus, 1);
  info.usable_cpus = std::clamp<std::size_t>(info.usable_cpus, 1, info.logical_cpus);
  if (!info.smt.has_value() && !info.core_classes.empty()) {
    info.smt = std::ranges::any_of(info.core_classes, [](const CoreClass& group) {
      return group.logical > group.physical;
    });
  }
  return info;
}

// Powers of two up to the usable CPU count, plus the boundaries between core
// kinds: the fastest class's physical cores, all physical cores, all logical
// CPUs and the usable CPUs. Efficiency usually drops at one of these.
inline std::vector<std::size_t> ScalingWorkerCounts(const MachineInfo& machine) {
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

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_APPS_REPORT_MACHINE_INFO_H_
