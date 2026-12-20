// The hardware ceiling of criterion 5. Each CPU contributes the rate it reaches
// alone, relative to one worker with no restriction (the baseline). The
// ceiling for N workers is the sum of the N fastest such rates: an upper bound
// on what N workers can do on this machine whatever the code, so the share of
// it that the batch reaches judges the code and not the mix of cores.

#ifndef SENSOR_FUSION_APPS_REPORT_SCALING_CEILING_H_
#define SENSOR_FUSION_APPS_REPORT_SCALING_CEILING_H_

#include <algorithm>
#include <cstddef>
#include <functional>
#include <numeric>
#include <span>
#include <string>
#include <vector>

namespace sensor_fusion {

// One core class as batch_scaling measured it.
struct ClassRate {
  std::string kind;
  // Usable logical CPUs of each physical core that has any.
  std::vector<std::size_t> core_cpus;
  // One worker alone on one CPU of the class, relative to the baseline.
  double core_rate = 0.0;
  // What each further worker on the same physical core adds (SMT), relative
  // to the baseline. 0 without SMT.
  double sibling_rate = 0.0;
};

// The rate of every usable CPU: one core rate per physical core and one
// sibling rate per further CPU on it.
inline std::vector<double> CpuRates(std::span<const ClassRate> classes) {
  std::vector<double> rates;
  for (const ClassRate& group : classes) {
    for (const std::size_t cpus : group.core_cpus) {
      if (cpus == 0) {
        continue;
      }
      rates.push_back(group.core_rate);
      rates.insert(rates.end(), cpus - 1, group.sibling_rate);
    }
  }
  std::ranges::sort(rates, std::greater<>());
  return rates;
}

// The speedup over the baseline that workers workers could reach at most:
// the sum of the workers fastest CPU rates. With more workers than CPUs the
// extra workers add nothing.
inline double CeilingSpeedup(std::span<const ClassRate> classes,
                             std::size_t workers) {
  const std::vector<double> rates = CpuRates(classes);
  const std::size_t used = std::min(workers, rates.size());
  return std::accumulate(rates.begin(),
                         rates.begin() + static_cast<std::ptrdiff_t>(used), 0.0);
}

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_APPS_REPORT_SCALING_CEILING_H_
