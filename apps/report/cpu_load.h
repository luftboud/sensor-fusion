// Measures how busy the whole system's CPUs are over a short window, from the
// counters that macOS, Linux and Windows expose to any user. Needs no root.

#ifndef SENSOR_FUSION_APPS_REPORT_CPU_LOAD_H_
#define SENSOR_FUSION_APPS_REPORT_CPU_LOAD_H_

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <thread>

#if defined(__APPLE__)
#include <mach/mach.h>
#elif defined(__linux__)
#include <fstream>
#include <string>
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace sensor_fusion {
namespace cpu_load_detail {

// Time all CPUs together spent busy and in total since boot, in the
// platform's own unit. Only differences between two readings mean anything.
struct CpuTicks {
  std::uint64_t busy = 0;
  std::uint64_t total = 0;
};

inline std::optional<CpuTicks> ReadCpuTicks() {
#if defined(__APPLE__)
  host_cpu_load_info_data_t load{};
  mach_msg_type_number_t count = HOST_CPU_LOAD_INFO_COUNT;
  const mach_port_t host = mach_host_self();
  const kern_return_t result = host_statistics(
      host, HOST_CPU_LOAD_INFO, reinterpret_cast<host_info_t>(&load), &count);
  mach_port_deallocate(mach_task_self(), host);
  if (result != KERN_SUCCESS) {
    return std::nullopt;
  }
  const std::uint64_t busy = std::uint64_t{load.cpu_ticks[CPU_STATE_USER]} +
                             load.cpu_ticks[CPU_STATE_SYSTEM] +
                             load.cpu_ticks[CPU_STATE_NICE];
  return CpuTicks{busy, busy + load.cpu_ticks[CPU_STATE_IDLE]};
#elif defined(__linux__)
  // First line: cpu user nice system idle iowait irq softirq steal guest ...
  // guest time is already counted in user, so it is left out.
  std::ifstream stat("/proc/stat");
  std::string label;
  std::uint64_t user = 0;
  std::uint64_t nice = 0;
  std::uint64_t system = 0;
  std::uint64_t idle = 0;
  std::uint64_t iowait = 0;
  std::uint64_t irq = 0;
  std::uint64_t softirq = 0;
  std::uint64_t steal = 0;
  if (!(stat >> label >> user >> nice >> system >> idle >> iowait >> irq >>
        softirq >> steal) ||
      label != "cpu") {
    return std::nullopt;
  }
  const std::uint64_t busy = user + nice + system + irq + softirq + steal;
  return CpuTicks{busy, busy + idle + iowait};
#elif defined(_WIN32)
  FILETIME idle{};
  FILETIME kernel{};
  FILETIME user{};
  if (GetSystemTimes(&idle, &kernel, &user) == 0) {
    return std::nullopt;
  }
  const auto ticks = [](const FILETIME& time) {
    return (static_cast<std::uint64_t>(time.dwHighDateTime) << 32U) |
           time.dwLowDateTime;
  };
  // Kernel time includes idle time.
  const std::uint64_t total = ticks(kernel) + ticks(user);
  return CpuTicks{total - std::min(total, ticks(idle)), total};
#else
  return std::nullopt;
#endif
}

}  // namespace cpu_load_detail

// How many of cpu_count CPUs were busy, on average, during the next window.
// Call it while this process is idle to see what other processes use.
// nullopt when the platform gives no counters or the window saw no ticks.
inline std::optional<double> SampleBusyCpus(std::size_t cpu_count,
                                            std::chrono::milliseconds window) {
  const auto first = cpu_load_detail::ReadCpuTicks();
  std::this_thread::sleep_for(window);
  const auto second = cpu_load_detail::ReadCpuTicks();
  if (!first.has_value() || !second.has_value() ||
      second->total <= first->total || second->busy < first->busy) {
    return std::nullopt;
  }
  const auto busy = static_cast<double>(second->busy - first->busy);
  const auto total = static_cast<double>(second->total - first->total);
  return std::clamp(busy / total, 0.0, 1.0) * static_cast<double>(cpu_count);
}

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_APPS_REPORT_CPU_LOAD_H_
