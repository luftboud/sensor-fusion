// Small JSON writers shared by the report programs: string literals,
// optional numbers and the machine object of machine_info.h. The machine
// object has the same shape in every program, so tools/report.py reads it
// with one function.

#ifndef SENSOR_FUSION_APPS_REPORT_JSON_WRITER_H_
#define SENSOR_FUSION_APPS_REPORT_JSON_WRITER_H_

#include <cstddef>
#include <iomanip>
#include <optional>
#include <ostream>
#include <string_view>

#include "machine_info.h"

namespace sensor_fusion {

// Writes text as a JSON string literal.
inline void WriteJsonString(std::ostream& out, std::string_view text) {
  out << '"';
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      out << '\\' << c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      out << R"(\u)" << std::hex << std::setw(4) << std::setfill('0')
          << static_cast<int>(c) << std::dec << std::setfill(' ');
    } else {
      out << c;
    }
  }
  out << '"';
}

inline void WriteOptional(std::ostream& out, const std::optional<double>& value) {
  if (value.has_value()) {
    out << *value;
  } else {
    out << "null";
  }
}

inline void WriteMachine(std::ostream& out, const MachineInfo& machine) {
  out << "  \"machine\": {\n    \"os\": ";
  WriteJsonString(out, machine.os);
  out << ",\n    \"arch\": ";
  WriteJsonString(out, machine.arch);
  out << ",\n    \"cpu_model\": ";
  if (machine.cpu_model.has_value()) {
    WriteJsonString(out, *machine.cpu_model);
  } else {
    out << "null";
  }
  out << ",\n    \"logical_cpus\": " << machine.logical_cpus
      << ",\n    \"usable_cpus\": " << machine.usable_cpus
      << ",\n    \"smt\": ";
  if (machine.smt.has_value()) {
    out << (*machine.smt ? "true" : "false");
  } else {
    out << "null";
  }
  out << ",\n    \"core_classes\": [";
  for (std::size_t i = 0; i < machine.core_classes.size(); ++i) {
    const CoreClass& group = machine.core_classes[i];
    out << (i == 0 ? "\n" : ",\n") << "      {\"kind\": ";
    WriteJsonString(out, group.kind);
    out << ", \"physical\": " << group.physical
        << ", \"logical\": " << group.logical << ", \"max_mhz\": ";
    WriteOptional(out, group.max_mhz);
    out << "}";
  }
  out << (machine.core_classes.empty() ? "]\n  },\n" : "\n    ]\n  },\n");
}

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_APPS_REPORT_JSON_WRITER_H_
