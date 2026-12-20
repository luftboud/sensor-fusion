#include <algorithm>
#include <chrono>
#include <cstddef>
#include <iostream>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "cpu_affinity.h"
#include "cpu_load.h"
#include "machine_info.h"
#include "scaling_ceiling.h"

namespace {

using sensor_fusion::AllowedCpus;
using sensor_fusion::CeilingSpeedup;
using sensor_fusion::ClassRate;
using sensor_fusion::CoreClass;
using sensor_fusion::kCpuAffinitySupported;
using sensor_fusion::ScopedCpuAffinity;
using sensor_fusion::DetectMachine;
using sensor_fusion::MachineInfo;
using sensor_fusion::SampleBusyCpus;
using sensor_fusion::ScalingWorkerCounts;

int failure_count = 0;

bool Check(bool ok, const char* text, int line) {
  if (!ok) {
    std::cerr << "line " << line << ": " << text << '\n';
    ++failure_count;
  }
  return ok;
}

#define CHECK(condition) \
  Check(static_cast<bool>(condition), #condition, __LINE__)

// The machine this test runs on: whatever it is, the description must be
// self-consistent.
void TestDetectedMachine() {
  const MachineInfo machine = DetectMachine();
  CHECK(machine.os == "macos" || machine.os == "linux" ||
        machine.os == "windows" || machine.os == "other");
  CHECK(machine.arch == "arm64" || machine.arch == "x86_64" ||
        machine.arch == "other");
#if defined(__APPLE__)
  CHECK(machine.os == "macos");
#elif defined(__linux__)
  CHECK(machine.os == "linux");
#elif defined(_WIN32)
  CHECK(machine.os == "windows");
#endif
  CHECK(machine.logical_cpus >= 1);
  CHECK(machine.usable_cpus >= 1);
  CHECK(machine.usable_cpus <= machine.logical_cpus);
  if (machine.cpu_model.has_value()) {
    CHECK(!machine.cpu_model->empty());
  }

  std::size_t logical = 0;
  for (const CoreClass& group : machine.core_classes) {
    CHECK(group.kind == "performance" || group.kind == "mid" ||
          group.kind == "efficiency" || group.kind == "uniform");
    CHECK(group.physical >= 1);
    CHECK(group.logical >= group.physical);
    if (group.max_mhz.has_value()) {
      CHECK(*group.max_mhz > 0.0);
    }
    logical += group.logical;
  }
  if (!machine.core_classes.empty()) {
    CHECK(logical == machine.logical_cpus);
    CHECK(machine.smt.has_value());
    CHECK((machine.core_classes.size() == 1) ==
          (machine.core_classes.front().kind == "uniform"));
  }
#if defined(__APPLE__) || defined(__linux__) || defined(_WIN32)
  CHECK(!machine.core_classes.empty());
#endif

  // CPU numbers: on Linux and Windows every core lists its logical CPUs, and
  // every CPU belongs to one core. macOS does not number them.
  std::set<int> numbered;
  std::size_t listed = 0;
  for (const CoreClass& group : machine.core_classes) {
#if defined(__linux__) || defined(_WIN32)
    CHECK(group.cores.size() == group.physical);
#elif defined(__APPLE__)
    CHECK(group.cores.empty());
#endif
    std::size_t cpus = 0;
    for (const std::vector<int>& core : group.cores) {
      CHECK(!core.empty());
      CHECK(std::ranges::is_sorted(core));
      cpus += core.size();
      listed += core.size();
      numbered.insert(core.begin(), core.end());
    }
    if (!group.cores.empty()) {
      CHECK(cpus == group.logical);
    }
  }
  CHECK(numbered.size() == listed);  // No CPU is in two cores.
}

void TestBusyCpus() {
  const MachineInfo machine = DetectMachine();
  const std::optional<double> busy =
      SampleBusyCpus(machine.logical_cpus, std::chrono::milliseconds{200});
#if defined(__APPLE__) || defined(__linux__) || defined(_WIN32)
  CHECK(busy.has_value());
#endif
  if (busy.has_value()) {
    CHECK(*busy >= 0.0);
    CHECK(*busy <= static_cast<double>(machine.logical_cpus));
  }
}

CoreClass Class(std::string kind, std::size_t physical, std::size_t logical) {
  CoreClass group;
  group.kind = std::move(kind);
  group.physical = physical;
  group.logical = logical;
  return group;
}

MachineInfo Machine(std::size_t logical, std::size_t usable,
                    std::vector<CoreClass> classes) {
  MachineInfo machine;
  machine.logical_cpus = logical;
  machine.usable_cpus = usable;
  machine.core_classes = std::move(classes);
  return machine;
}

void TestWorkerCounts() {
  using Counts = std::vector<std::size_t>;
  // Apple M1: 4 P + 4 E, no SMT.
  CHECK(ScalingWorkerCounts(Machine(8, 8, {Class("performance", 4, 4),
                                           Class("efficiency", 4, 4)})) ==
        Counts({1, 2, 4, 8}));
  // Apple M3 Pro: 6 P + 6 E. The P-core boundary is not a power of two.
  CHECK(ScalingWorkerCounts(Machine(12, 12, {Class("performance", 6, 6),
                                             Class("efficiency", 6, 6)})) ==
        Counts({1, 2, 4, 6, 8, 12}));
  // Intel i9-13900K: 8 P with SMT + 16 E.
  CHECK(ScalingWorkerCounts(Machine(32, 32, {Class("performance", 8, 16),
                                             Class("efficiency", 16, 16)})) ==
        Counts({1, 2, 4, 8, 16, 24, 32}));
  // AMD with SMT: 6 cores, 12 logical CPUs.
  CHECK(ScalingWorkerCounts(Machine(12, 12, {Class("uniform", 6, 12)})) ==
        Counts({1, 2, 4, 6, 8, 12}));
  // A container that may use 3 of 16 CPUs: nothing above the usable count.
  CHECK(ScalingWorkerCounts(Machine(16, 3, {Class("uniform", 8, 16)})) ==
        Counts({1, 2, 3}));
  // Unknown topology and a single CPU.
  CHECK(ScalingWorkerCounts(Machine(6, 6, {})) == Counts({1, 2, 4, 6}));
  CHECK(ScalingWorkerCounts(Machine(1, 1, {})) == Counts({1}));
}

bool Near(double actual, double expected) {
  return actual > expected - 1e-9 && actual < expected + 1e-9;
}

ClassRate Rate(std::string kind, std::vector<std::size_t> core_cpus,
               double core_rate, double sibling_rate) {
  ClassRate rate;
  rate.kind = std::move(kind);
  rate.core_cpus = std::move(core_cpus);
  rate.core_rate = core_rate;
  rate.sibling_rate = sibling_rate;
  return rate;
}

void TestCeiling() {
  // An i9-13980HX-like CPU: 8 P cores with SMT, 16 E cores. The fastest CPUs
  // come first: P cores, then E cores, then the SMT siblings of the P cores.
  const std::vector<ClassRate> hybrid = {
      Rate("performance", std::vector<std::size_t>(8, 2), 1.0, 0.3),
      Rate("efficiency", std::vector<std::size_t>(16, 1), 0.56, 0.0)};
  CHECK(Near(CeilingSpeedup(hybrid, 1), 1.0));
  CHECK(Near(CeilingSpeedup(hybrid, 8), 8.0));
  CHECK(Near(CeilingSpeedup(hybrid, 16), 8.0 + (8 * 0.56)));
  CHECK(Near(CeilingSpeedup(hybrid, 24), 8.0 + (16 * 0.56)));
  CHECK(Near(CeilingSpeedup(hybrid, 32), 8.0 + (16 * 0.56) + (8 * 0.3)));
  CHECK(Near(CeilingSpeedup(hybrid, 40), CeilingSpeedup(hybrid, 32)));

  // SMT worth more than an E core: the siblings come before the E cores.
  const std::vector<ClassRate> strong_smt = {
      Rate("performance", {2, 2}, 1.0, 0.6),
      Rate("efficiency", {1, 1}, 0.5, 0.0)};
  CHECK(Near(CeilingSpeedup(strong_smt, 3), 2.6));
  CHECK(Near(CeilingSpeedup(strong_smt, 6), 4.2));

  // Uniform cores without SMT: the ceiling is the worker count.
  const std::vector<ClassRate> uniform = {
      Rate("uniform", std::vector<std::size_t>(4, 1), 1.0, 0.0)};
  CHECK(Near(CeilingSpeedup(uniform, 3), 3.0));
  CHECK(Near(CeilingSpeedup(uniform, 4), 4.0));
  CHECK(Near(CeilingSpeedup({}, 4), 0.0));
}

// Affinity is set and put back; on macOS it is unsupported.
void TestAffinity() {
  const auto before = AllowedCpus();
  CHECK(before.has_value() == kCpuAffinitySupported);
  if (!before.has_value()) {
    const std::vector<int> any{0};
    const ScopedCpuAffinity pinned(any);
    CHECK(!pinned.ok());
    return;
  }
  CHECK(!before->empty());
  CHECK(std::ranges::is_sorted(*before));
  {
    const std::vector<int> one{before->front()};
    const ScopedCpuAffinity pinned(one);
    CHECK(pinned.ok());
    CHECK(AllowedCpus() == std::optional<std::vector<int>>(one));
  }
  CHECK(AllowedCpus() == before);
  {
    const std::vector<int> none;
    const ScopedCpuAffinity pinned(none);
    CHECK(!pinned.ok());
  }
  CHECK(AllowedCpus() == before);
}

void TestClassKinds() {
  using sensor_fusion::machine_info_detail::ClassKind;
  CHECK(ClassKind(0, 1) == "uniform");
  CHECK(ClassKind(0, 2) == "performance");
  CHECK(ClassKind(1, 2) == "efficiency");
  CHECK(ClassKind(1, 3) == "mid");
  CHECK(ClassKind(2, 3) == "efficiency");
}

#if defined(__linux__)
void TestCpuList() {
  using sensor_fusion::machine_info_detail::ParseCpuList;
  CHECK(ParseCpuList("0-3,8,10-11") == std::set<int>({0, 1, 2, 3, 8, 10, 11}));
  CHECK(ParseCpuList("5") == std::set<int>({5}));
  CHECK(ParseCpuList("").empty());
  CHECK(ParseCpuList("0-x").empty());
}
#endif

}  // namespace

int main() {
  TestDetectedMachine();
  TestBusyCpus();
  TestWorkerCounts();
  TestCeiling();
  TestAffinity();
  TestClassKinds();
#if defined(__linux__)
  TestCpuList();
#endif
  return failure_count == 0 ? 0 : 1;
}
