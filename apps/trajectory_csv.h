#ifndef SENSOR_FUSION_APPS_TRAJECTORY_CSV_H_
#define SENSOR_FUSION_APPS_TRAJECTORY_CSV_H_

#include <array>
#include <charconv>
#include <span>
#include <string>
#include <string_view>
#include <system_error>

#include "sensor_fusion/ekf/state.h"

namespace sensor_fusion {

inline constexpr std::string_view kEstimatesHeader =
    "t,east,north,yaw,v,std_east,std_north,updated";

// The shortest text that reads back as the same double, as std::to_chars
// gives it. The same value always gives the same text.
inline void AppendNumber(double value, std::string& line) {
  std::array<char, 32> buffer = {};
  const std::to_chars_result result =
      std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
  // 32 characters hold every double; ec is set only if they did not.
  if (result.ec == std::errc()) {
    line.append(buffer.data(), result.ptr);
  }
}

inline std::string EstimatesCsv(std::span<const EkfEstimate> estimates) {
  std::string text(kEstimatesHeader);
  text += '\n';
  for (const EkfEstimate& estimate : estimates) {
    for (const double value : {
             estimate.t,
             estimate.state.east,
             estimate.state.north,
             estimate.state.yaw,
             estimate.state.v,
             estimate.std_east,
             estimate.std_north,
         }) {
      AppendNumber(value, text);
      text += ',';
    }
    text += estimate.updated ? "1\n" : "0\n";
  }
  return text;
}

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_APPS_TRAJECTORY_CSV_H_
