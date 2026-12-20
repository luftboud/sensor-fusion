// Restricts this process to some CPUs and puts the old set back, so that
// batch_scaling can measure one core class at a time. Threads started while
// the restriction holds inherit it: on Linux from the calling thread, on
// Windows from the process. macOS has no CPU affinity. Needs no root.

#ifndef SENSOR_FUSION_APPS_REPORT_CPU_AFFINITY_H_
#define SENSOR_FUSION_APPS_REPORT_CPU_AFFINITY_H_

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#if defined(__linux__)
#include <sched.h>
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

#if defined(__linux__) || defined(_WIN32)
inline constexpr bool kCpuAffinitySupported = true;
#else
inline constexpr bool kCpuAffinitySupported = false;
#endif

// The CPUs this process (on Linux, the calling thread) may run on now,
// ascending. nullopt where affinity is unsupported or cannot be read.
inline std::optional<std::vector<int>> AllowedCpus() {
#if defined(__linux__)
  cpu_set_t mask;
  CPU_ZERO(&mask);
  if (sched_getaffinity(0, sizeof(mask), &mask) != 0) {
    return std::nullopt;
  }
  std::vector<int> cpus;
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
    if (CPU_ISSET(cpu, &mask)) {
      cpus.push_back(cpu);
    }
  }
  return cpus;
#elif defined(_WIN32)
  DWORD_PTR process_mask = 0;
  DWORD_PTR system_mask = 0;
  if (GetProcessAffinityMask(GetCurrentProcess(), &process_mask, &system_mask) == 0) {
    return std::nullopt;
  }
  std::vector<int> cpus;
  const auto mask = static_cast<std::uint64_t>(process_mask);
  for (int cpu = 0; cpu < 64; ++cpu) {
    if ((mask >> static_cast<unsigned>(cpu)) & 1U) {
      cpus.push_back(cpu);
    }
  }
  return cpus;
#else
  return std::nullopt;
#endif
}

// Lets this process run only on cpus. False if cpus is empty, a number is out
// of range, the system refuses, or affinity is unsupported.
inline bool SetAllowedCpus(std::span<const int> cpus) {
  if (cpus.empty()) {
    return false;
  }
#if defined(__linux__)
  cpu_set_t mask;
  CPU_ZERO(&mask);
  for (const int cpu : cpus) {
    if (cpu < 0 || cpu >= CPU_SETSIZE) {
      return false;
    }
    CPU_SET(cpu, &mask);
  }
  return sched_setaffinity(0, sizeof(mask), &mask) == 0;
#elif defined(_WIN32)
  std::uint64_t mask = 0;
  for (const int cpu : cpus) {
    if (cpu < 0 || cpu >= 64) {
      return false;
    }
    mask |= std::uint64_t{1} << static_cast<unsigned>(cpu);
  }
  return SetProcessAffinityMask(GetCurrentProcess(),
                                static_cast<DWORD_PTR>(mask)) != 0;
#else
  return false;
#endif
}

// Restricts the process to cpus for its lifetime and restores the CPUs it
// had before. ok() is false when the restriction could not be set; then
// nothing was changed.
class ScopedCpuAffinity {
 public:
  explicit ScopedCpuAffinity(std::span<const int> cpus)
      : saved_(AllowedCpus()), ok_(saved_.has_value() && SetAllowedCpus(cpus)) {}
  ScopedCpuAffinity(const ScopedCpuAffinity&) = delete;
  ScopedCpuAffinity& operator=(const ScopedCpuAffinity&) = delete;
  ScopedCpuAffinity(ScopedCpuAffinity&&) = delete;
  ScopedCpuAffinity& operator=(ScopedCpuAffinity&&) = delete;
  ~ScopedCpuAffinity() {
    if (ok_) {
      SetAllowedCpus(*saved_);
    }
  }

  [[nodiscard]] bool ok() const { return ok_; }

 private:
  std::optional<std::vector<int>> saved_;
  bool ok_;
};

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_APPS_REPORT_CPU_AFFINITY_H_
