// Criterion 5, comparison with Eigen: time of one Predict and one Update of
// the planar filter on four kinds of matrices, and of the matrix operations
// of the filter's size.
//
//   static, dynamic             include/matrix, as in ekf_bench
//   eigen_fixed, eigen_dynamic  Eigen, through benchmarks/eigen_ekf.h
//
// All four filters are the same PlanarEkfCore code, so the step times differ
// only by the matrix library. They are measured in one process, with the
// timing plan of ekf_bench, so that one run compares them under the same
// conditions. Before timing, the program checks that the Eigen filters agree
// with the static one on the synthetic drives of accuracy, and writes the
// largest difference for tools/report.py.
//
// Usage: eigen_bench [--out DIR]

#include <Eigen/Core>
#include <Eigen/LU>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "bench.h"
#include "eigen_ekf.h"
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

using eigen_ekf::PlanarEkfEigen;
using eigen_ekf::PlanarEkfEigenDynamic;

constexpr std::string_view kUsage = "usage: eigen_bench [--out DIR]\n";
// The same plan as ekf_bench, so the two programs' rows can be compared.
constexpr std::size_t kPrimeSteps = 1000;
constexpr double kImuDt = 0.01;
constexpr std::chrono::milliseconds kSpinUp{500};
constexpr bench::Plan kStepPlan{.warmup = 3, .repeats = 31, .calls = 1000};
constexpr bench::Plan kMatrixPlan{.warmup = 3, .repeats = 31, .calls = 10000};
// The agreement check runs the drives of accuracy: seeds 1 to 20, with the
// default outage.
constexpr std::uint64_t kAgreementSeeds = 20;

std::string CompilerText() {
#ifdef __clang__
  return std::string("clang ") + __clang_version__;
#elif defined(__GNUC__)
  return std::string("gcc ") + __VERSION__;
#else
  return "unknown";
#endif
}

bool Optimized() {
#ifdef __OPTIMIZE__
  return true;
#else
  return false;
#endif
}

std::string EigenVersion() {
#ifdef EIGEN_VERSION_STRING
  return EIGEN_VERSION_STRING;
#else
  return std::to_string(EIGEN_WORLD_VERSION) + "." +
         std::to_string(EIGEN_MAJOR_VERSION) + "." +
         std::to_string(EIGEN_MINOR_VERSION);
#endif
}

struct Row {
  std::string matrices;  // static, dynamic, eigen_fixed or eigen_dynamic.
  std::size_t size = 0;  // Matrix size; 0 for a filter step.
  std::string op;
  std::size_t calls = 0;
  bench::Stats ns;
};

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

// Untimed filter steps, so the CPU has left its idle clock before the first
// row. See ekf_bench.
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
// timer, as in ekf_bench.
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

// The matrices of ekf_bench: diagonally dominant and non-symmetric, so the
// inverse never meets a small pivot.
double FillValue(std::size_t r, std::size_t c, std::size_t n, double shift) {
  return r == c ? static_cast<double>(n) + 1.0 + shift
                : 1.0 / (1.0 + static_cast<double>(r) +
                         (2.0 * static_cast<double>(c)) + shift);
}

template <typename M>
void Fill(M& m, std::size_t n, double shift) {
  for (std::size_t r = 0; r < n; ++r) {
    for (std::size_t c = 0; c < n; ++c) {
      if constexpr (requires { m.coeffRef(Eigen::Index{}, Eigen::Index{}); }) {
        m.coeffRef(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c)) =
            FillValue(r, c, n, shift);
      } else {
        m(r, c) = FillValue(r, c, n, shift);
      }
    }
  }
}

// The inverse of either library; the product and the sum are operators in
// both.
template <typename M>
auto Inverse(const M& m) {
  if constexpr (requires { m.inverse(); }) {
    return M(m.inverse());
  } else {
    return inverse(m);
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
           const auto inverted = Inverse(a);
           bench::DoNotOptimize(inverted);
         }));
}

template <std::size_t N>
void MeasureSize(std::vector<Row>& rows) {
  constexpr auto kN = static_cast<int>(N);
  constexpr auto kIndex = static_cast<Eigen::Index>(N);
  MeasureMatrixOps("static", N, SquareMatrix<double, N>{}, SquareMatrix<double, N>{}, rows);
  MeasureMatrixOps("dynamic", N, Matrix<double, 0, 0>(N, N), Matrix<double, 0, 0>(N, N), rows);
  MeasureMatrixOps("eigen_fixed", N, Eigen::Matrix<double, kN, kN>{},
                   Eigen::Matrix<double, kN, kN>{}, rows);
  MeasureMatrixOps("eigen_dynamic", N, Eigen::MatrixXd(kIndex, kIndex),
                   Eigen::MatrixXd(kIndex, kIndex), rows);
}

// The largest difference of each Eigen filter from RunEkf() over the drives
// of accuracy.
struct Agreement {
  double fixed = 0.0;
  double dynamic = 0.0;
};

Agreement MeasureAgreement() {
  Agreement agreement;
  for (std::uint64_t seed = 1; seed <= kAgreementSeeds; ++seed) {
    SyntheticConfig sensor;
    sensor.seed = seed;
    const auto drive = GenerateScenario(DemoDrive(), sensor);
    if (!drive.has_value()) {
      throw std::runtime_error("cannot build the synthetic drive");
    }
    EkfConfig config;
    config.initial_state = drive->reference.front().state;
    const std::vector<EkfEstimate> ours = RunEkf(drive->imu, drive->gnss, config);
    agreement.fixed = std::max(
        agreement.fixed,
        eigen_ekf::MaxDifference(ours, eigen_ekf::RunEkfEigen(drive->imu, drive->gnss, config)));
    agreement.dynamic = std::max(
        agreement.dynamic,
        eigen_ekf::MaxDifference(
            ours, eigen_ekf::RunEkfEigenDynamic(drive->imu, drive->gnss, config)));
  }
  return agreement;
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

// A difference that is not finite is written as null: JSON has no infinity.
void WriteDifference(std::ostream& out, double value) {
  if (std::isfinite(value)) {
    out << value;
  } else {
    out << "null";
  }
}

void Run(const std::filesystem::path& out_dir) {
  const MachineInfo machine = DetectMachine();
  if (!Optimized()) {
    std::cerr << "eigen_bench: warning: built without optimization; "
                 "configure with -DCMAKE_BUILD_TYPE=Release\n";
  }

  const Agreement agreement = MeasureAgreement();

  const StepInputs inputs = MakeStepInputs();
  SpinUp(inputs);
  std::vector<Row> steps;
  MeasureSteps("static", Prime(internal::PlanarEkf(EkfConfig{}), inputs), inputs, steps);
  MeasureSteps("dynamic", Prime(internal::PlanarEkfDynamic(DynamicEkfConfig{}), inputs),
               inputs, steps);
  MeasureSteps("eigen_fixed", Prime(PlanarEkfEigen(EkfConfig{}), inputs), inputs, steps);
  MeasureSteps("eigen_dynamic", Prime(PlanarEkfEigenDynamic(EkfConfig{}), inputs),
               inputs, steps);

  std::vector<Row> matrix_ops;
  MeasureSize<4>(matrix_ops);
  MeasureSize<internal::kPlanarStateSize>(matrix_ops);

  std::filesystem::create_directories(out_dir);
  const auto path = out_dir / "eigen_bench.json";
  std::ofstream json(path);
  json.exceptions(std::ios::failbit | std::ios::badbit);
  json << std::setprecision(std::numeric_limits<double>::max_digits10)
       << "{\n  \"schema\": 1,\n  \"producer\": \"eigen_bench\",\n";
  WriteMachine(json, machine);
  json << R"(  "build": {"type": )";
  WriteJsonString(json, SF_BENCH_BUILD_TYPE);
  json << R"(, "optimized": )" << (Optimized() ? "true" : "false")
       << R"(, "compiler": )";
  WriteJsonString(json, CompilerText());
  json << R"(, "flags": )";
  WriteJsonString(json, SF_BENCH_CXX_FLAGS);
  json << R"(, "autovectorization": )" << (SF_BENCH_AUTOVECTORIZE != 0 ? "true" : "false")
       << "},\n" << R"(  "eigen": {"version": )";
  WriteJsonString(json, EigenVersion());
  json << R"(, "simd": )";
  WriteJsonString(json, Eigen::SimdInstructionSetsInUse());
  json << "},\n" << R"(  "simd": {"enabled": )" << (MATRIX_USE_SIMD != 0 ? "true" : "false")
       << R"(, "backend": )";
  WriteJsonString(json, simd::backend_name());
  json << R"(, "doubles_per_register": )" << simd::width << "},\n"
       << R"(  "agreement": {"seeds": )" << kAgreementSeeds
       << R"(, "max_difference": {"eigen_fixed": )";
  WriteDifference(json, agreement.fixed);
  json << R"(, "eigen_dynamic": )";
  WriteDifference(json, agreement.dynamic);
  json << "}},\n"
       << "  \"state_size\": " << internal::kPlanarStateSize << ",\n"
       << "  \"warmup\": " << kStepPlan.warmup << ",\n"
       << "  \"repeats\": " << kStepPlan.repeats << ",\n";
  WriteRows(json, "steps", steps);
  json << ",\n";
  WriteRows(json, "matrix_ops", matrix_ops);
  json << "\n}\n";
  json.close();
  std::cerr << "eigen_bench: wrote " << path << '\n';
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
    std::cerr << "eigen_bench: " << error.what() << '\n';
    return 1;
  }
}
