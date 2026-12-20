// Timing harness of ekf_bench: a repeat loop around a callable, summary
// statistics of the repeats, and a barrier that keeps the optimizer from
// removing or hoisting the measured work. No framework is used.

#ifndef SENSOR_FUSION_BENCHMARKS_BENCH_H_
#define SENSOR_FUSION_BENCHMARKS_BENCH_H_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

namespace sensor_fusion::bench {

// Tells the compiler that value is read and that any memory may have
// changed. Called on the inputs before an operation and on its result after,
// it stops the operation from being removed as dead code or computed once
// outside the loop.
template <typename T>
inline void DoNotOptimize(const T& value) {
#if defined(__GNUC__) || defined(__clang__)
  __asm__ __volatile__("" : : "m"(value) : "memory");
#else
  static const volatile void* sink = nullptr;
  sink = &value;
#endif
}

// Nanoseconds per call over the repeats, after warm-up. stddev is the sample
// standard deviation of the repeats.
struct Stats {
  double mean = 0.0;
  double stddev = 0.0;
  double min = 0.0;
  double median = 0.0;
  double max = 0.0;
};

inline Stats Summarize(std::vector<double> samples) {
  if (samples.size() < 2) {
    throw std::invalid_argument("at least two repeats are needed");
  }
  std::sort(samples.begin(), samples.end());
  const auto count = static_cast<double>(samples.size());
  const double mean = std::accumulate(samples.begin(), samples.end(), 0.0) / count;
  double squares = 0.0;
  for (const double sample : samples) {
    squares += (sample - mean) * (sample - mean);
  }
  const std::size_t middle = samples.size() / 2;
  const double median = samples.size() % 2 == 1
                            ? samples[middle]
                            : 0.5 * (samples[middle - 1] + samples[middle]);
  return {.mean = mean,
          .stddev = std::sqrt(squares / (count - 1.0)),
          .min = samples.front(),
          .median = median,
          .max = samples.back()};
}

struct Plan {
  std::size_t warmup = 3;
  std::size_t repeats = 31;
  std::size_t calls = 1000;  // Calls of the operation in one repeat.
};

// Runs warmup + repeats repeats. Each repeat calls setup() outside the timer,
// then times calls invocations of op(i), i = 0 .. calls - 1, and records the
// nanoseconds per call.
template <typename Setup, typename Op>
Stats Measure(const Plan& plan, Setup&& setup, Op&& op) {
  using Clock = std::chrono::steady_clock;
  std::vector<double> samples;
  samples.reserve(plan.repeats);
  for (std::size_t repeat = 0; repeat < plan.warmup + plan.repeats; ++repeat) {
    setup();
    const auto start = Clock::now();
    for (std::size_t i = 0; i < plan.calls; ++i) {
      op(i);
    }
    const auto stop = Clock::now();
    if (repeat >= plan.warmup) {
      const std::chrono::duration<double, std::nano> elapsed = stop - start;
      samples.push_back(elapsed.count() / static_cast<double>(plan.calls));
    }
  }
  return Summarize(std::move(samples));
}

}  // namespace sensor_fusion::bench

#endif  // SENSOR_FUSION_BENCHMARKS_BENCH_H_
