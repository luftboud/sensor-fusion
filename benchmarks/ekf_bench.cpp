// Criterion 4: time of one Predict and one Update of the static and the
// dynamic filter, and of the matrix operations of the filter's size.
//
// MATRIX_USE_SIMD is fixed at compile time, so the program is built twice:
// ekf_bench with the SIMD path of include/matrix and ekf_bench_scalar with
// MATRIX_USE_SIMD=0 and the compiler's auto-vectorization turned off. Each
// build writes its own JSON, with the static speedup of each step computed
// here; tools/report.py puts the two files together in
// docs/report/benchmarks.md.
//
// Usage: ekf_bench [--out DIR]

#include <array>
#include <chrono>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "bench.h"
#include "json_writer.h"
#include "machine_info.h"
#include "matrix/matrix.h"
#include "matrix/simd.h"
#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/ekf_dynamic.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/sim/synthetic_drive.h"

// Set by CMakeLists.txt. The fallbacks keep the file compiling on its own.
#ifndef SF_BENCH_BUILD_TYPE
#define SF_BENCH_BUILD_TYPE ""
#endif
#ifndef SF_BENCH_CXX_FLAGS
#define SF_BENCH_CXX_FLAGS ""
#endif
#ifndef SF_BENCH_AUTOVECTORIZE
#define SF_BENCH_AUTOVECTORIZE 1
#endif

namespace sensor_fusion {
namespace {

constexpr std::string_view kUsage = "usage: ekf_bench [--out DIR]\n";
// IMU steps the filter runs before it is measured, so the covariance factor
// has the fill and magnitudes of a filter in use, not the diagonal prior.
constexpr std::size_t kPrimeSteps = 1000;
constexpr double kImuDt = 0.01;
constexpr std::chrono::milliseconds kSpinUp{500};

constexpr bench::Plan kStepPlan{.warmup = 3, .repeats = 31, .calls = 1000};
constexpr bench::Plan kMatrixPlan{.warmup = 3, .repeats = 31, .calls = 10000};

std::string CompilerText() {
#if defined(__clang__)
  return std::string("clang ") + __clang_version__;
#elif defined(__GNUC__)
  return std::string("gcc ") + __VERSION__;
#elif defined(_MSC_VER)
  return "msvc " + std::to_string(_MSC_FULL_VER);
#else
  return "unknown";
#endif
}

bool Optimized() {
#if defined(__OPTIMIZE__)
  return true;
#elif defined(_MSC_VER) && defined(NDEBUG)
  return true;
#else
  return false;
#endif
}

struct Row {
  std::string matrices;  // "static" or "dynamic".
  std::size_t size = 0;  // Matrix size; 0 for a filter step.
  std::string op;
  std::size_t calls = 0;
  bench::Stats ns;
};

// The inputs of the filter steps: the demo drive's IMU samples and GNSS
// fixes, and a filter primed on its first kPrimeSteps steps.
struct StepInputs {
  std::vector<PlanarImu> imu;
  std::vector<GnssFix> gnss;
};

StepInputs MakeStepInputs() {
  const auto drive = GenerateScenario(DemoDrive(), SyntheticConfig{});
  if (!drive.has_value() || drive->imu.size() < kPrimeSteps ||
      drive->gnss.empty()) {
    throw std::runtime_error("the demo drive is too short");
  }
  return {.imu = drive->imu, .gnss = drive->gnss};
}

template <typename Filter>
Filter Prime(Filter filter, const StepInputs& inputs) {
  std::size_t next_fix = 0;
  for (std::size_t i = 0; i < kPrimeSteps; ++i) {
    filter.Predict(inputs.imu[i], kImuDt);
    const double t = inputs.imu[i].t + kImuDt;
    while (next_fix < inputs.gnss.size() && inputs.gnss[next_fix].t <= t) {
      filter.Update(inputs.gnss[next_fix++]);
    }
  }
  return filter;
}

// Runs filter steps, untimed, for kSpinUp of wall time, so the CPU has left
// its idle clock and the scheduler has placed the thread before the first
// measurement. Without it the first rows measured are slower and noisier.
void SpinUp(const StepInputs& inputs) {
  using Clock = std::chrono::steady_clock;
  const auto end = Clock::now() + kSpinUp;
  internal::PlanarEkf filter(EkfConfig{});
  std::size_t i = 0;
  while (Clock::now() < end) {
    filter.Predict(inputs.imu[i % inputs.imu.size()], kImuDt);
    filter.Update(inputs.gnss[i % inputs.gnss.size()]);
    ++i;
  }
  bench::DoNotOptimize(filter);
}

// Every repeat starts from a copy of the primed filter, made outside the
// timer, so the repeats measure the same state and the dynamic filter's copy
// does not count as a step allocation.
template <typename Filter>
void MeasureSteps(const std::string& name, const Filter& primed,
                  const StepInputs& inputs, std::vector<Row>& rows) {
  Filter work = primed;
  const auto reset = [&] { work = primed; };
  const std::size_t samples = inputs.imu.size() - kPrimeSteps;

  const bench::Stats predict = bench::Measure(kStepPlan, reset, [&](std::size_t i) {
    work.Predict(inputs.imu[kPrimeSteps + (i % samples)], kImuDt);
  });
  bench::DoNotOptimize(work);
  rows.push_back({.matrices = name, .op = "predict", .calls = kStepPlan.calls, .ns = predict});

  const bench::Stats update = bench::Measure(kStepPlan, reset, [&](std::size_t i) {
    work.Update(inputs.gnss[i % inputs.gnss.size()]);
  });
  bench::DoNotOptimize(work);
  rows.push_back({.matrices = name, .op = "update", .calls = kStepPlan.calls, .ns = update});
}

// A well-conditioned, non-symmetric matrix: diagonally dominant, so inverse
// never meets a small pivot.
template <typename M>
void Fill(M& m, std::size_t n, double shift) {
  for (std::size_t r = 0; r < n; ++r) {
    for (std::size_t c = 0; c < n; ++c) {
      m(r, c) = r == c ? static_cast<double>(n) + 1.0 + shift
                       : 1.0 / (1.0 + static_cast<double>(r) + (2.0 * static_cast<double>(c)) + shift);
    }
  }
}

template <typename M>
void MeasureMatrixOps(const std::string& name, std::size_t n, M a, M b,
                      std::vector<Row>& rows) {
  Fill(a, n, 0.0);
  Fill(b, n, 0.5);
  const auto none = [] {};
  const auto record = [&](const char* op, const bench::Stats& ns) {
    rows.push_back({.matrices = name, .size = n, .op = op, .calls = kMatrixPlan.calls, .ns = ns});
  };

  record("multiply", bench::Measure(kMatrixPlan, none, [&](std::size_t /*i*/) {
           bench::DoNotOptimize(a);
           bench::DoNotOptimize(b);
           const M product = a * b;
           bench::DoNotOptimize(product);
         }));
  record("add", bench::Measure(kMatrixPlan, none, [&](std::size_t /*i*/) {
           bench::DoNotOptimize(a);
           bench::DoNotOptimize(b);
           const M sum = a + b;
           bench::DoNotOptimize(sum);
         }));
  record("inverse", bench::Measure(kMatrixPlan, none, [&](std::size_t /*i*/) {
           bench::DoNotOptimize(a);
           const M inverted = inverse(a);
           bench::DoNotOptimize(inverted);
         }));
}

template <std::size_t N>
void MeasureSize(std::vector<Row>& rows) {
  MeasureMatrixOps("static", N, SquareMatrix<double, N>{}, SquareMatrix<double, N>{}, rows);
  MeasureMatrixOps("dynamic", N, Matrix<double, 0, 0>(N, N), Matrix<double, 0, 0>(N, N), rows);
}

void WriteStats(std::ostream& out, const bench::Stats& ns) {
  out << R"("ns": {"mean": )" << ns.mean << R"(, "stddev": )" << ns.stddev
      << R"(, "min": )" << ns.min << R"(, "median": )" << ns.median
      << R"(, "max": )" << ns.max << '}';
}

void WriteRows(std::ostream& out, std::string_view key, const std::vector<Row>& rows) {
  out << "  \"" << key << "\": [\n";
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const Row& row = rows[i];
    out << "    {\"matrices\": ";
    WriteJsonString(out, row.matrices);
    if (row.size != 0) {
      out << ", \"size\": " << row.size;
    }
    out << ", \"op\": ";
    WriteJsonString(out, row.op);
    out << ", \"calls_per_repeat\": " << row.calls << ", ";
    WriteStats(out, row.ns);
    out << (i + 1 == rows.size() ? "}\n" : "},\n");
  }
  out << "  ]";
}

const Row& FindStep(const std::vector<Row>& steps, std::string_view matrices,
                    std::string_view op) {
  for (const Row& row : steps) {
    if (row.matrices == matrices && row.op == op) {
      return row;
    }
  }
  throw std::logic_error("missing step row");
}

// Criterion 4: mean dynamic time over mean static time, per step.
void WriteSpeedup(std::ostream& out, const std::vector<Row>& steps) {
  out << R"(  "static_speedup": {)";
  const std::array ops{"predict", "update"};
  for (std::size_t i = 0; i < ops.size(); ++i) {
    const double speedup = FindStep(steps, "dynamic", ops[i]).ns.mean /
                           FindStep(steps, "static", ops[i]).ns.mean;
    out << (i == 0 ? "" : ", ") << '"' << ops[i] << "\": " << speedup;
  }
  out << "},\n";
}

void Run(const std::filesystem::path& out_dir) {
  const MachineInfo machine = DetectMachine();
  const bool simd_on = MATRIX_USE_SIMD != 0;
  if (!Optimized()) {
    std::cerr << "ekf_bench: warning: built without optimization; "
                 "configure with -DCMAKE_BUILD_TYPE=Release\n";
  }

  const StepInputs inputs = MakeStepInputs();
  SpinUp(inputs);
  std::vector<Row> steps;
  MeasureSteps("static", Prime(internal::PlanarEkf(EkfConfig{}), inputs), inputs, steps);
  MeasureSteps("dynamic", Prime(internal::PlanarEkfDynamic(DynamicEkfConfig{}), inputs),
               inputs, steps);

  std::vector<Row> matrix_ops;
  MeasureSize<4>(matrix_ops);
  MeasureSize<internal::kPlanarStateSize>(matrix_ops);

  std::filesystem::create_directories(out_dir);
  const auto path = out_dir / (simd_on ? "ekf_bench_simd.json" : "ekf_bench_scalar.json");
  std::ofstream json(path);
  json.exceptions(std::ios::failbit | std::ios::badbit);
  json << std::setprecision(std::numeric_limits<double>::max_digits10)
       << "{\n  \"schema\": 1,\n  \"producer\": \"ekf_bench\",\n";
  WriteMachine(json, machine);
  json << R"(  "build": {"type": )";
  WriteJsonString(json, SF_BENCH_BUILD_TYPE);
  json << R"(, "optimized": )" << (Optimized() ? "true" : "false")
       << R"(, "compiler": )";
  WriteJsonString(json, CompilerText());
  json << R"(, "flags": )";
  WriteJsonString(json, SF_BENCH_CXX_FLAGS);
  json << R"(, "autovectorization": )" << (SF_BENCH_AUTOVECTORIZE != 0 ? "true" : "false")
       << "},\n"
       << R"(  "simd": {"enabled": )" << (simd_on ? "true" : "false")
       << R"(, "backend": )";
  WriteJsonString(json, simd::backend_name());
  json << R"(, "doubles_per_register": )" << simd::width << "},\n";
  WriteSpeedup(json, steps);
  json
       << "  \"state_size\": " << internal::kPlanarStateSize << ",\n"
       << "  \"warmup\": " << kStepPlan.warmup << ",\n"
       << "  \"repeats\": " << kStepPlan.repeats << ",\n";
  WriteRows(json, "steps", steps);
  json << ",\n";
  WriteRows(json, "matrix_ops", matrix_ops);
  json << "\n}\n";
  json.close();
  std::cerr << "ekf_bench: wrote " << path << '\n';
}

int Main(std::span<char* const> args) {
  if (args.size() == 2 &&
      (std::string_view(args[1]) == "--help" || std::string_view(args[1]) == "-h")) {
    std::cout << kUsage;
    return 0;
  }
  if (args.size() == 1) {
    Run("build/report/ekf_bench");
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
    std::cerr << "ekf_bench: " << error.what() << '\n';
    return 1;
  }
}
