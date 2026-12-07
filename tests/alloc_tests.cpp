// Criterion 4: the hot path of the static filter does not allocate.
//
// This file replaces the global operator new and operator delete with
// versions that count calls while a measurement window is open. The window
// covers only the Predict / Update loop of PlanarEkf. RunEkf is not used,
// because it fills a std::vector with estimates.
//
// The same loop on PlanarEkfDynamic must allocate. That run is the control:
// it shows that the counter sees allocations made inside the filter.

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <new>
#include <span>
#include <stdexcept>

#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/ekf_dynamic.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/sim/synthetic_drive.h"

namespace {

std::atomic<bool> counting{false};
std::atomic<std::size_t> allocation_count{0};

void* CountedAllocate(std::size_t size) {
  if (counting.load(std::memory_order_relaxed)) {
    allocation_count.fetch_add(1, std::memory_order_relaxed);
  }
  // malloc(0) may return null; operator new must not.
  void* pointer = std::malloc(size == 0 ? 1 : size);
  if (pointer == nullptr) {
    throw std::bad_alloc();
  }
  return pointer;
}

void* CountedAllocateAligned(std::size_t size, std::align_val_t alignment) {
  if (counting.load(std::memory_order_relaxed)) {
    allocation_count.fetch_add(1, std::memory_order_relaxed);
  }
  const auto align = static_cast<std::size_t>(alignment);
  // aligned_alloc needs a size that is a multiple of the alignment.
  const std::size_t rounded = ((size == 0 ? 1 : size) + align - 1) / align * align;
  void* pointer = std::aligned_alloc(align, rounded);
  if (pointer == nullptr) {
    throw std::bad_alloc();
  }
  return pointer;
}

}  // namespace

// Every replaceable form of new is defined, so no allocation bypasses the
// counter.
void* operator new(std::size_t size) { return CountedAllocate(size); }
void* operator new[](std::size_t size) { return CountedAllocate(size); }
void* operator new(std::size_t size, const std::nothrow_t& /*tag*/) noexcept {
  try {
    return CountedAllocate(size);
  } catch (const std::bad_alloc&) {
    return nullptr;
  }
}
void* operator new[](std::size_t size, const std::nothrow_t& /*tag*/) noexcept {
  try {
    return CountedAllocate(size);
  } catch (const std::bad_alloc&) {
    return nullptr;
  }
}
void* operator new(std::size_t size, std::align_val_t alignment) {
  return CountedAllocateAligned(size, alignment);
}
void* operator new[](std::size_t size, std::align_val_t alignment) {
  return CountedAllocateAligned(size, alignment);
}
void* operator new(std::size_t size, std::align_val_t alignment,
                   const std::nothrow_t& /*tag*/) noexcept {
  try {
    return CountedAllocateAligned(size, alignment);
  } catch (const std::bad_alloc&) {
    return nullptr;
  }
}
void* operator new[](std::size_t size, std::align_val_t alignment,
                     const std::nothrow_t& /*tag*/) noexcept {
  try {
    return CountedAllocateAligned(size, alignment);
  } catch (const std::bad_alloc&) {
    return nullptr;
  }
}

void operator delete(void* pointer) noexcept { std::free(pointer); }
void operator delete[](void* pointer) noexcept { std::free(pointer); }
void operator delete(void* pointer, std::size_t /*size*/) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, std::size_t /*size*/) noexcept {
  std::free(pointer);
}
void operator delete(void* pointer, std::align_val_t /*alignment*/) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, std::align_val_t /*alignment*/) noexcept {
  std::free(pointer);
}
void operator delete(void* pointer, std::size_t /*size*/,
                     std::align_val_t /*alignment*/) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, std::size_t /*size*/,
                       std::align_val_t /*alignment*/) noexcept {
  std::free(pointer);
}
// The nothrow forms of delete are not replaced. The runtime calls them only
// when a constructor throws after new (std::nothrow), and the library
// versions forward to the plain and aligned forms above.

namespace {

using sensor_fusion::DemoDrive;
using sensor_fusion::DynamicEkfConfig;
using sensor_fusion::EkfConfig;
using sensor_fusion::GenerateScenario;
using sensor_fusion::GnssFix;
using sensor_fusion::internal::PlanarEkf;
using sensor_fusion::PlanarImu;
using sensor_fusion::Scenario;
using sensor_fusion::SyntheticConfig;
using sensor_fusion::internal::PlanarEkfDynamic;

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

struct LoopResult {
  std::size_t allocations = 0;
  std::size_t predicts = 0;
  std::size_t updates = 0;
  double east = 0.0;
  double north = 0.0;
};

// Follows RunEkf's step order, without the output series. One difference:
// a fix at imu.front().t gets Predict with dt = 0 before its Update, where
// RunEkf applies it as an initial Update. Only the filter steps run inside
// the window. Nothing in the window prints.
template <typename Filter>
LoopResult MeasureLoop(Filter& filter, std::span<const PlanarImu> imu,
                       std::span<const GnssFix> gnss) {
  LoopResult result;
  double time = imu.front().t;
  std::size_t next_fix = 0;

  allocation_count.store(0, std::memory_order_relaxed);
  counting.store(true, std::memory_order_seq_cst);
  for (std::size_t i = 1; i < imu.size(); ++i) {
    const double step_end = imu[i].t;
    while (next_fix < gnss.size() && gnss[next_fix].t <= step_end) {
      const GnssFix& fix = gnss[next_fix++];
      if (fix.t < time) {
        continue;
      }
      filter.Predict(imu[i - 1], fix.t - time);
      filter.Update(fix);
      time = fix.t;
      ++result.predicts;
      ++result.updates;
    }
    if (time < step_end) {
      filter.Predict(imu[i - 1], step_end - time);
      time = step_end;
      ++result.predicts;
    }
  }
  counting.store(false, std::memory_order_seq_cst);
  result.allocations = allocation_count.load(std::memory_order_relaxed);

  // The final position shows that the filter ran the drive without diverging.
  const auto estimate = filter.Estimate(time, false);
  result.east = estimate.state.east;
  result.north = estimate.state.north;
  return result;
}

Scenario MakeDrive() {
  const auto drive = GenerateScenario(DemoDrive(), SyntheticConfig{});
  if (!drive || drive->imu.size() < 2 || drive->gnss.empty()) {
    throw std::runtime_error("Could not generate the synthetic drive");
  }
  return *drive;
}

void TestStaticFilterDoesNotAllocate(const Scenario& drive) {
  PlanarEkf filter(EkfConfig{});
  const LoopResult result = MeasureLoop(filter, drive.imu, drive.gnss);
  CHECK(result.predicts >= drive.imu.size() - 1);
  CHECK(result.updates > 0);
  CHECK(std::isfinite(result.east) && std::isfinite(result.north));
  CHECK(result.allocations == 0);
  std::cout << "PlanarEkf: " << result.predicts << " Predict, "
            << result.updates << " Update, " << result.allocations
            << " allocations\n";
}

// Control: the dynamic filter keeps its matrices on the heap, so the counter
// must see allocations inside the filter. If it does not, the test above
// proves nothing. How many there are per step is not part of the check.
void TestDynamicFilterAllocates(const Scenario& drive) {
  PlanarEkfDynamic filter(DynamicEkfConfig{});
  const LoopResult result = MeasureLoop(filter, drive.imu, drive.gnss);
  CHECK(result.allocations > 0);
  std::cout << "PlanarEkfDynamic (control): " << result.predicts
            << " Predict, " << result.updates << " Update, "
            << result.allocations << " allocations\n";
}

}  // namespace

int main() {
  const Scenario drive = MakeDrive();
  TestStaticFilterDoesNotAllocate(drive);
  TestDynamicFilterAllocates(drive);
  return failure_count == 0 ? 0 : 1;
}
