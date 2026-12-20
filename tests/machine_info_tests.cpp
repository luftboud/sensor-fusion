#include <chrono>
#include <cstddef>
#include <iostream>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "cpu_load.h"
#include "machine_info.h"

namespace {

using sensor_fusion::CoreClass;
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
  CHECK(ScalingWorkerCounts(Machine(8, 8, {{"performance", 4, 4, std::nullopt},
                                           {"efficiency", 4, 4, std::nullopt}})) ==
        Counts({1, 2, 4, 8}));
  // Apple M3 Pro: 6 P + 6 E. The P-core boundary is not a power of two.
  CHECK(ScalingWorkerCounts(Machine(12, 12, {{"performance", 6, 6, std::nullopt},
                                             {"efficiency", 6, 6, std::nullopt}})) ==
        Counts({1, 2, 4, 6, 8, 12}));
  // Intel i9-13900K: 8 P with SMT + 16 E.
  CHECK(ScalingWorkerCounts(Machine(32, 32, {{"performance", 8, 16, std::nullopt},
                                             {"efficiency", 16, 16, std::nullopt}})) ==
        Counts({1, 2, 4, 8, 16, 24, 32}));
  // AMD with SMT: 6 cores, 12 logical CPUs.
  CHECK(ScalingWorkerCounts(Machine(12, 12, {{"uniform", 6, 12, std::nullopt}})) ==
        Counts({1, 2, 4, 6, 8, 12}));
  // A container that may use 3 of 16 CPUs: nothing above the usable count.
  CHECK(ScalingWorkerCounts(Machine(16, 3, {{"uniform", 8, 16, std::nullopt}})) ==
        Counts({1, 2, 3}));
  // Unknown topology and a single CPU.
  CHECK(ScalingWorkerCounts(Machine(6, 6, {})) == Counts({1, 2, 4, 6}));
  CHECK(ScalingWorkerCounts(Machine(1, 1, {})) == Counts({1}));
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
  TestClassKinds();
#if defined(__linux__)
  TestCpuList();
#endif
  return failure_count == 0 ? 0 : 1;
}
