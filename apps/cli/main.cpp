#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "../trajectory_csv.h"
#include "sensor_fusion/ekf/ekf.h"
#include "sensor_fusion/ekf/metrics.h"
#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/ekf/state.h"
#include "sensor_fusion/io/imu/imu.h"
#include "sensor_fusion/io/kitti/kitti_scenario.h"
#include "sensor_fusion/io/nmea/nmea_framer.h"
#include "sensor_fusion/io/nmea/nmea_sentences.h"
#include "sensor_fusion/io/nmea/nmea_tokeniser.h"
#include "sensor_fusion/io/text.h"

namespace sensor_fusion {
namespace {

namespace fs = std::filesystem;

constexpr int kExitDataError = 1;
constexpr int kExitUsage = 2;
constexpr std::string_view kTrajectoryName = "trajectory.csv";
constexpr std::string_view kMetricsName = "metrics.json";
constexpr std::string_view kImuHeader = "t,ax,wz";

constexpr std::string_view kUsage =
    "Sensor Fusion | Planar EKF\n"
    "\n"
    "Usage\n"
    "  sensor_fusion_cli --nmea FILE --imu FILE [--out DIR]\n"
    "                    [--initial-yaw RAD] [--initial-speed M/S]\n"
    "  sensor_fusion_cli --kitti DIR [--out DIR]\n"
    "  sensor_fusion_cli --help\n"
    "\n"
    "Inputs\n"
    "  --nmea FILE          Checksummed NMEA log (GGA or RMC fixes)\n"
    "  --imu FILE           CSV with header t,ax,wz (s, m/s^2, rad/s)\n"
    "                       t=0 is the first valid NMEA fix\n"
    "  --kitti DIR          KITTI drive or its oxts directory\n"
    "  --initial-yaw RAD    Heading east=0, counterclockwise positive (default 0)\n"
    "  --initial-speed M/S  Initial forward speed (default 0)\n"
    "\n"
    "Outputs\n"
    "  --out DIR            Write trajectory.csv and metrics.json (default build/cli)\n"
    "  Exit codes           0 success, 1 data or I/O error, 2 invalid arguments\n";

struct Options {
  std::string nmea;
  std::string imu;
  std::string kitti;
  fs::path out = "build/cli";
  std::optional<double> initial_yaw;
  std::optional<double> initial_speed;
};

struct Argument {
  std::string_view flag;
  std::string_view value;
};

void SetOption(Options& options, Argument argument) {
  const auto [flag, value] = argument;
  if (flag == "--nmea") {
    options.nmea = value;
  } else if (flag == "--imu") {
    options.imu = value;
  } else if (flag == "--kitti") {
    options.kitti = value;
  } else if (flag == "--out") {
    options.out = value;
  } else if (flag == "--initial-yaw" || flag == "--initial-speed") {
    const auto number = internal::ParseDouble(value);
    if (!number.has_value()) {
      throw std::invalid_argument(std::string(flag) + " needs a finite number");
    }
    (flag == "--initial-yaw" ? options.initial_yaw : options.initial_speed) = number;
  } else {
    throw std::invalid_argument("unknown option " + std::string(flag));
  }
}

Options ParseArguments(std::span<char* const> arguments) {
  Options options;
  std::vector<std::string_view> seen;
  for (std::size_t i = 0; i < arguments.size(); i += 2) {
    const std::string_view flag = arguments[i];
    if (i + 1 == arguments.size()) {
      throw std::invalid_argument(std::string(flag) + " needs a value");
    }
    const std::string_view value = arguments[i + 1];
    if (value.empty() || value.starts_with("--") || value == "-h") {
      throw std::invalid_argument(std::string(flag) + " needs a value");
    }
    if (std::ranges::find(seen, flag) != seen.end()) {
      throw std::invalid_argument(std::string(flag) + " was specified twice");
    }
    seen.push_back(flag);

    SetOption(options, {.flag = flag, .value = value});
  }
  if (options.kitti.empty()) {
    if (options.nmea.empty() || options.imu.empty()) {
      throw std::invalid_argument("provide --nmea FILE and --imu FILE, or --kitti DIR");
    }
  } else if (!options.nmea.empty() || !options.imu.empty() ||
             options.initial_yaw.has_value() || options.initial_speed.has_value()) {
    throw std::invalid_argument("--kitti cannot be combined with NMEA/IMU options");
  }
  return options;
}

std::ifstream OpenLog(const std::string& path) {
  if (!fs::is_regular_file(path)) {
    throw std::runtime_error(path + ": expected a regular file");
  }
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error(path + ": cannot open file");
  }
  return input;
}

std::vector<PlanarImu> ReadImuLog(const std::string& path) {
  auto input = OpenLog(path);
  std::string line;
  if (!std::getline(input, line) || internal::StripTrailingWhitespace(line) != kImuHeader) {
    throw std::runtime_error(path + ": expected IMU CSV header t,ax,wz");
  }

  std::vector<PlanarImu> samples;
  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    const auto text = internal::StripTrailingWhitespace(line);
    if (text.empty()) {
      continue;
    }
    const auto fields = SplitFields(text, ',');
    if (fields.has_value() && fields->size() == 3) {
      const auto t = internal::ParseDouble(fields->field(0));
      const auto ax = internal::ParseDouble(fields->field(1));
      const auto wz = internal::ParseDouble(fields->field(2));
      if (t.has_value() && ax.has_value() && wz.has_value() &&
          (samples.empty() || *t > samples.back().t)) {
        samples.push_back({.t = *t, .ax = *ax, .wz = *wz});
        continue;
      }
    }
    throw std::runtime_error(path + ": line " + std::to_string(line_number) +
                             ": expected finite t,ax,wz with strictly increasing t");
  }
  if (input.bad() || samples.empty()) {
    throw std::runtime_error(path + ": could not read IMU samples");
  }
  return samples;
}

std::vector<GnssFix> ReadNmeaLog(const std::string& path) {
  auto input = OpenLog(path);
  NmeaParser parser;
  NmeaGnssProjector projector;
  std::vector<GnssFix> fixes;
  std::size_t line_number = 0;
  for (std::string line; std::getline(input, line);) {
    ++line_number;
    for (const char byte : line) {
      parser.ReceiveByte(static_cast<unsigned char>(byte));
    }
    // Also frame a complete last sentence when the log has no final newline.
    if (!parser.ReceiveByte('\n')) {
      continue;
    }
    const auto fix = projector.PushSentence(parser.sentence());
    if (!fix.has_value()) {
      continue;
    }
    if (!fixes.empty() && fix->t < fixes.back().t) {
      throw std::runtime_error(path + ": line " + std::to_string(line_number) +
                               ": NMEA fix time went backwards");
    }
    // GGA and RMC can carry the same fix. Keep the first sentence at each time.
    if (fixes.empty() || fix->t > fixes.back().t) {
      fixes.push_back(*fix);
    }
  }
  if (input.bad() || fixes.empty()) {
    throw std::runtime_error(path + ": could not read valid GGA or RMC fixes");
  }
  return fixes;
}

Scenario ReadKittiDrive(fs::path path) {
  if (fs::is_directory(path / "oxts") && !fs::exists(path / "timestamps.txt")) {
    path /= "oxts";
  }
  const auto drive = ReadKittiOxts(path.string());
  if (!drive.ok()) {
    throw std::runtime_error(path.string() + ": " + std::string(ToString(drive.error)) +
                             " (sample " + std::to_string(drive.index) + ")");
  }

  Scenario scenario = KittiScenario(drive);
  scenario.gnss.reserve(scenario.reference.size());
  for (const auto& sample : scenario.reference) {
    scenario.gnss.push_back({
        .t = sample.t,
        .east = sample.state.east,
        .north = sample.state.north,
    });
  }
  return scenario;
}

std::string MetricsJson(const Scenario& scenario, std::span<const EkfEstimate> estimates,
                        std::size_t used_fixes) {
  const double duration_s = estimates.back().t - estimates.front().t;
  if (!std::isfinite(duration_s)) {
    throw std::runtime_error("IMU time range is too large");
  }
  std::string duration;
  AppendNumber(duration_s, duration);
  const auto updates = std::ranges::count(estimates, true, &EkfEstimate::updated);

  std::string rmse = "null";
  if (!scenario.reference.empty()) {
    const auto errors = PositionErrors(estimates, scenario.reference);
    if (errors.has_value()) {
      const auto value = Rmse(*errors);
      if (value.has_value() && std::isfinite(*value)) {
        rmse.clear();
        AppendNumber(*value, rmse);
      }
    }
  }

  const bool kitti = !scenario.reference.empty();
  return std::string("{\n  \"schema\": 1,\n  \"producer\": \"sensor_fusion_cli\",\n") +
         R"(  "source": ")" + (kitti ? "kitti" : "nmea_imu") + "\",\n" +
         "  \"steps\": " + std::to_string(estimates.size()) + ",\n" +
         "  \"duration_s\": " + duration + ",\n" +
         "  \"gnss_fixes\": " + std::to_string(scenario.gnss.size()) + ",\n" +
         "  \"gnss_fixes_used\": " + std::to_string(used_fixes) + ",\n" +
         "  \"updated_steps\": " + std::to_string(updates) + ",\n" +
         "  \"position_rmse_vs_oxts_m\": " + rmse + "\n}\n";
}

// Only one invocation stages outputs in a given directory at a time.
class StagedOutputs {
 public:
  explicit StagedOutputs(const fs::path& out) : stage_(out / ".sensor_fusion_cli.tmp") {
    fs::create_directories(out);
    if (!fs::create_directory(stage_)) {
      throw std::runtime_error(stage_.string() + ": output staging directory already exists");
    }
  }
  StagedOutputs(const StagedOutputs&) = delete;
  StagedOutputs& operator=(const StagedOutputs&) = delete;

  ~StagedOutputs() {
    if (!keep_for_recovery_) {
      std::error_code error;
      fs::remove_all(stage_, error);
    }
  }

  [[nodiscard]] const fs::path& path() const { return stage_; }
  void KeepForRecovery() { keep_for_recovery_ = true; }

 private:
  fs::path stage_;
  bool keep_for_recovery_ = false;
};

void WriteFile(const fs::path& path, std::string_view contents) {
  std::ofstream file(path, std::ios::binary);
  file << contents;
  file.close();
  if (!file) {
    throw std::runtime_error(path.string() + ": cannot write output");
  }
}

struct OutputContents {
  std::string trajectory;
  std::string metrics;
};

void WriteOutputs(const Options& options, const OutputContents& contents) {
  StagedOutputs stage(options.out);
  const auto trajectory = options.out / kTrajectoryName;
  const auto metrics = options.out / kMetricsName;

  for (const auto& path : {trajectory, metrics}) {
    const auto status = fs::symlink_status(path);
    if (!fs::exists(status)) {
      continue;
    }
    if (!fs::is_regular_file(status)) {
      throw std::runtime_error(path.string() + ": expected a regular output file");
    }
    if ((!options.nmea.empty() && fs::equivalent(path, options.nmea)) ||
        (!options.imu.empty() && fs::equivalent(path, options.imu))) {
      throw std::runtime_error(path.string() + ": output would replace an input log");
    }
  }

  WriteFile(stage.path() / kTrajectoryName, contents.trajectory);
  WriteFile(stage.path() / kMetricsName, contents.metrics);

  // Keep the old trajectory available in case the second rename fails.
  const auto previous_trajectory = stage.path() / "previous.csv";
  const bool had_trajectory = fs::exists(trajectory);
  if (had_trajectory) {
    fs::copy_file(trajectory, previous_trajectory);
  }
  fs::rename(stage.path() / kTrajectoryName, trajectory);
  try {
    fs::rename(stage.path() / kMetricsName, metrics);
  } catch (const fs::filesystem_error& error) {
    std::error_code restore_error;
    if (had_trajectory) {
      fs::rename(previous_trajectory, trajectory, restore_error);
    } else {
      fs::remove(trajectory, restore_error);
    }
    if (restore_error) {
      stage.KeepForRecovery();
      throw std::runtime_error(std::string(error.what()) +
                               "; cannot restore trajectory: " + restore_error.message() +
                               " (staged files in " + stage.path().string() + ")");
    }
    throw;
  }
}

void Run(const Options& options) {
  const bool kitti = !options.kitti.empty();
  const Scenario scenario = kitti ? ReadKittiDrive(options.kitti) : Scenario{
      .imu = ReadImuLog(options.imu),
      .gnss = ReadNmeaLog(options.nmea),
      .reference = {},
  };
  const double first_time = scenario.imu.front().t;
  const double last_time = scenario.imu.back().t;
  const auto first_fix = std::ranges::lower_bound(scenario.gnss, first_time, {}, &GnssFix::t);
  const auto past_last_fix = std::ranges::upper_bound(scenario.gnss, last_time, {}, &GnssFix::t);
  if (first_fix == past_last_fix) {
    throw std::runtime_error("no GNSS fix overlaps the IMU timestamps; check the log clocks");
  }

  EkfConfig config;
  if (kitti) {
    config.initial_state = scenario.reference.front().state;
    config.accel_noise_density = 0.3;
    config.gyro_noise_density = 0.03;
  } else {
    config.initial_state.yaw = options.initial_yaw.value_or(0.0);
    config.initial_state.v = options.initial_speed.value_or(0.0);
  }

  const auto estimates = RunEkf(scenario.imu, scenario.gnss, config);
  const auto used_fixes = static_cast<std::size_t>(past_last_fix - first_fix);
  WriteOutputs(options, {
      .trajectory = EstimatesCsv(estimates),
      .metrics = MetricsJson(scenario, estimates, used_fixes),
  });
  std::cerr << "Sensor Fusion | " << (kitti ? "KITTI" : "NMEA + IMU") << '\n'
            << "  " << estimates.size() << " estimates, " << used_fixes << " GNSS fixes used\n"
            << "  Trajectory  " << (options.out / kTrajectoryName).string() << '\n'
            << "  Metrics     " << (options.out / kMetricsName).string() << '\n';
}

}  // namespace
}  // namespace sensor_fusion

int main(int argc, char* argv[]) try {
  using namespace sensor_fusion;
  const std::span<char* const> arguments(argv, static_cast<std::size_t>(argc));
  if (arguments.size() == 2 &&
      (std::string_view(arguments[1]) == "--help" || std::string_view(arguments[1]) == "-h")) {
    std::cerr << kUsage;
    return 0;
  }

  Options options;
  try {
    options = ParseArguments(arguments.empty() ? arguments : arguments.subspan(1));
  } catch (const std::invalid_argument& error) {
    std::cerr << "sensor_fusion_cli: " << error.what() << "\nRun sensor_fusion_cli --help.\n";
    return kExitUsage;
  }
  Run(options);
  return 0;
} catch (const std::exception& error) {
  std::cerr << "sensor_fusion_cli: " << error.what() << '\n';
  return sensor_fusion::kExitDataError;
}
