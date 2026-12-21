#ifndef SENSOR_FUSION_IO_NMEA_NMEA_SENTENCES_H_
#define SENSOR_FUSION_IO_NMEA_NMEA_SENTENCES_H_

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string_view>
#include <system_error>

#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/io/local_projection.h"
#include "sensor_fusion/io/nmea/nmea_tokeniser.h"
#include "sensor_fusion/io/text.h"

namespace sensor_fusion {

// 1 international knot = 1852 m / 3600 s.
inline constexpr double kKnotsToMps = 1852.0 / 3600.0;

// Parsed fields of an NMEA 0183 GGA sentence (e.g. GPGGA, GNGGA).
struct GgaSentence {
  double utc_seconds    = 0.0;    // Seconds elapsed 00:00:00 UTC in [0, 86400).
  double latitude_deg   = 0.0;    // Decimal degrees in [-90, 90], north positive.
  double longitude_deg  = 0.0;    // Decimal degrees in [-180, 180], east positive.
  int fix_quality       = 0;      // NMEA quality indicator (1..8; 0 is rejected).
  int satellites        = 0;      // Number of satellites in use (>= 0).
  double hdop           = 0.0;    // Horizontal dilution of precision (>= 0).
};

// Parsed fields of an NMEA 0183 RMC sentence 
struct RmcSentence {
  double utc_seconds    = 0.0;    // Seconds since 00:00:00 UTC in [0, 86400).
  double latitude_deg   = 0.0;    // Decimal degrees in [-90, 90], north positive.
  double longitude_deg  = 0.0;    // Decimal degrees in [-180, 180], east positive.
  char status           = 'V';    // 'A' = active/valid ('V' is rejected).
  double speed_knots    = 0.0;    // Speed over ground in knots (>= 0).
  double course_deg     = 0.0;    // Angle in degrees [0, 360].

  [[nodiscard]] double speed_mps() const { return speed_knots * kKnotsToMps; }
};

namespace internal {

inline constexpr std::size_t  kGgaFieldCount      = 15;
inline constexpr std::size_t  kRmcMinFieldCount   = 12;
inline constexpr std::size_t  kRmcMaxFieldCount   = 14;
inline constexpr int          kMaxGgaFixQuality   = 8;
inline constexpr double       kSecondsPerDay      = 86400.0;
inline constexpr double       kHalfDaySeconds     = 43200.0;

inline bool IsAsciiDigits(std::string_view field) {
  return !field.empty() &&
         std::ranges::all_of(field, [](char c) { return c >= '0' && c <= '9'; });
}

// This function parses an unsigned integer made solely of ASCII digits. Rejects empty
// strings, signs, whitespace, decimal points and overflow. Every character is a
// digit, so std::from_chars either reads all of them or reports the overflow.
inline std::optional<int> ParseDigitsInt(std::string_view field) {
  if (!IsAsciiDigits(field)) {
    return std::nullopt;
  }
  int value = 0;
  const auto result =
      std::from_chars(field.data(), field.data() + field.size(), value);
  if (result.ec != std::errc{}) {
    return std::nullopt;
  }
  return value;
}

// Parses a non-negative plain decimal number ("digits" or "digits.digits").
// Rejects signs (including "-0.0"), exponents ("1e2"), leading/trailing dots
// (".9", "1."), whitespace, "nan", "inf" and out-of-range values.
inline std::optional<double> ParseUnsignedDecimal(std::string_view field) {
  const std::size_t dot = field.find('.');
  if (!IsAsciiDigits(field.substr(0, dot))) {
    return std::nullopt;
  }
  if (dot != std::string_view::npos &&
      !IsAsciiDigits(field.substr(dot + 1))) {
    return std::nullopt;
  }
  return ParseDouble(field);
}

// This function parses decimal fraction digits after '.'
inline std::optional<double> ParseDecimalFraction(std::string_view digits) {
  if (digits.empty())
  {
    return std::nullopt;
  }
  double fraction = 0.0;
  double scale = 0.1;
  for (const char c : digits)
  {
    if (c < '0' || c > '9')
    {
      return std::nullopt;
    }
    fraction += static_cast<double>(c - '0') * scale;
    scale *= 0.1;
  }
  return fraction;
}

// True when `tag` is a 5-character NMEA formatter: two upper-case letters of
// the talker ID followed by `type_3`, such as "GGA".
inline bool IsSentenceType(std::string_view tag, std::string_view type_3) {
  if (tag.size() != 5)
  {
    return false;
  }
  const auto is_upper = [](char c) { return c >= 'A' && c <= 'Z'; };
  return is_upper(tag[0]) && is_upper(tag[1]) && tag.substr(2) == type_3;
}

// This function parses NMEA UTC time ("hhmmss" or "hhmmss.sss...") into seconds since
// midnight in [0, 86400).
inline std::optional<double> ParseNmeaUtcTime(std::string_view field)
{
  if (field.size() < 6)
  {
    return std::nullopt;
  }
  const auto hours = ParseDigitsInt(field.substr(0, 2));
  const auto minutes = ParseDigitsInt(field.substr(2, 2));
  const auto seconds = ParseDigitsInt(field.substr(4, 2));
  if (!hours.has_value() || !minutes.has_value() || !seconds.has_value())
  {
    return std::nullopt;
  }
  if (*hours > 23 || *minutes > 59 || *seconds > 59)
  {
    return std::nullopt;
  }

  double fraction = 0.0;
  if (field.size() > 6)
  {
    if (field[6] != '.')
    {
      return std::nullopt;
    }
    const auto parsed_fraction = ParseDecimalFraction(field.substr(7));
    if (!parsed_fraction.has_value())
    {
      return std::nullopt;
    }
    fraction = *parsed_fraction;
  }

  const int whole_seconds = (*hours * 3600) + (*minutes * 60) + *seconds;
  return static_cast<double>(whole_seconds) + fraction;
}

struct CoordinateFormat {
  std::size_t degree_digits = 0;
  double max_degrees = 0.0;
  char positive_hemi = 'N';
  char negative_hemi = 'S';
};

// This function parses an NMEA coordinate ("ddmm[.mmm...]" or "dddmm[.mmm...]") and its
// hemisphere letter into signed decimal degrees.
inline std::optional<double> ParseNmeaCoordinate(std::string_view value,
                                                 std::string_view hemisphere,
                                                 const CoordinateFormat& fmt){
  if (hemisphere.size() != 1 || (hemisphere[0] != fmt.positive_hemi && hemisphere[0] != fmt.negative_hemi))
  {
    return std::nullopt;
  }
  const std::size_t integer_len = fmt.degree_digits + 2;
  if (value.size() < integer_len)
  {
    return std::nullopt;
  }

  const auto degrees = ParseDigitsInt(value.substr(0, fmt.degree_digits));
  const auto whole_minutes = ParseDigitsInt(value.substr(fmt.degree_digits, 2));
  if (!degrees.has_value() || !whole_minutes.has_value() || *whole_minutes >= 60)
  {
    return std::nullopt;
  }

  double frac_minutes = 0.0;
  if (value.size() > integer_len)
  {
    if (value[integer_len] != '.')
    {
      return std::nullopt;
    }
    const auto parsed_fraction = ParseDecimalFraction(value.substr(integer_len + 1));
    if (!parsed_fraction.has_value())
    {
      return std::nullopt;
    }
    frac_minutes = *parsed_fraction;
  }

  // At most 999 degrees and under 60 minutes, so the value is always finite.
  const double minutes = static_cast<double>(*whole_minutes) + frac_minutes;
  const double decimal = static_cast<double>(*degrees) + (minutes / 60.0);
  if (decimal > fmt.max_degrees)
  {
    return std::nullopt;
  }
  if (decimal == 0.0)
  {
    return 0.0;
  }
  return hemisphere[0] == fmt.negative_hemi ? -decimal : decimal;
}

inline std::optional<double> ParseNmeaLatitude(std::string_view value, std::string_view hemisphere) {
  constexpr CoordinateFormat kLatitudeFormat{
      .degree_digits = 2,
      .max_degrees = 90.0,
      .positive_hemi = 'N',
      .negative_hemi = 'S',
  };
  return ParseNmeaCoordinate(value, hemisphere, kLatitudeFormat);
}

inline std::optional<double> ParseNmeaLongitude(std::string_view value, std::string_view hemisphere) {
  constexpr CoordinateFormat kLongitudeFormat{
      .degree_digits = 3,
      .max_degrees = 180.0,
      .positive_hemi = 'E',
      .negative_hemi = 'W',
  };
  return ParseNmeaCoordinate(value, hemisphere, kLongitudeFormat);
}

}  // namespace internal

// This function parses tokenized fields of a GGA sentence (without '$' or '*hh').
// It rejects malformed fields and fixes with quality 0.
inline std::optional<GgaSentence> ParseGga(const NmeaFields& fields) {
  if (fields.size() != internal::kGgaFieldCount || !internal::IsSentenceType(fields.field(0), "GGA"))
  {
    return std::nullopt;
  }

  const auto utc_seconds = internal::ParseNmeaUtcTime(fields.field(1));
  const auto lat_deg = internal::ParseNmeaLatitude(fields.field(2), fields.field(3));
  const auto lon_deg = internal::ParseNmeaLongitude(fields.field(4), fields.field(5));
  const auto fix_quality = internal::ParseDigitsInt(fields.field(6));
  const auto satellites = internal::ParseDigitsInt(fields.field(7));
  const auto hdop = internal::ParseUnsignedDecimal(fields.field(8));

  if (!utc_seconds.has_value() || !lat_deg.has_value() ||
      !lon_deg.has_value() || !fix_quality.has_value() ||
      !satellites.has_value() || !hdop.has_value()) {
    return std::nullopt;
  }
  if (*fix_quality == 0 || *fix_quality > internal::kMaxGgaFixQuality)
  {
    return std::nullopt;
  }

  return GgaSentence{
    .utc_seconds = *utc_seconds,
    .latitude_deg = *lat_deg,
    .longitude_deg = *lon_deg,
    .fix_quality = *fix_quality,
    .satellites = *satellites,
    .hdop = *hdop,
  };
}

// This function parses the body of a GGA sentence (between '$' and '*').
inline std::optional<GgaSentence> ParseGga(std::string_view sentence) {
  const std::optional<NmeaFields> fields = SplitFields(sentence, ',');
  if (!fields.has_value())
  {
    return std::nullopt;
  }
  return ParseGga(*fields);
}

// This function parses tokenized fields of an RMC sentence (without '$' or '*hh').
// It rejects malformed fields and fixes whose status is not 'A' (such as 'V').
inline std::optional<RmcSentence> ParseRmc(const NmeaFields& fields) {
  if (fields.size() < internal::kRmcMinFieldCount ||
      fields.size() > internal::kRmcMaxFieldCount ||
      !internal::IsSentenceType(fields.field(0), "RMC")) {
    return std::nullopt;
  }

  const std::string_view status = fields.field(2);
  if (status != "A")
  {
    return std::nullopt;
  }

  const auto utc_seconds = internal::ParseNmeaUtcTime(fields.field(1));
  const auto lat_deg = internal::ParseNmeaLatitude(fields.field(3), fields.field(4));
  const auto lon_deg = internal::ParseNmeaLongitude(fields.field(5), fields.field(6));
  const auto speed_knots = internal::ParseUnsignedDecimal(fields.field(7));
  const auto course_deg = internal::ParseUnsignedDecimal(fields.field(8));

  if (!utc_seconds.has_value() || !lat_deg.has_value() ||
      !lon_deg.has_value() || !speed_knots.has_value() ||
      !course_deg.has_value()) {
    return std::nullopt;
  }
  if (*course_deg > 360.0)
  {
    return std::nullopt;
  }

  return RmcSentence{
      .utc_seconds = *utc_seconds,
      .latitude_deg = *lat_deg,
      .longitude_deg = *lon_deg,
      .status = 'A',
      .speed_knots = *speed_knots,
      .course_deg = *course_deg,
  };
}

// This function parses the body of an RMC sentence (between '$' and '*').
inline std::optional<RmcSentence> ParseRmc(std::string_view sentence) {
  const std::optional<NmeaFields> fields = SplitFields(sentence, ',');
  if (!fields.has_value())
  {
    return std::nullopt;
  }
  return ParseRmc(*fields);
}

// This function converts valid GNSS fixes (lat/lon + UTC time) to local GnssFix coordinates
// (t, east, north) anchored at the first valid fix
class NmeaGnssProjector {
 public:
  [[nodiscard]] bool has_origin() const { return has_origin_; }

  void Reset() {
    has_origin_ = false;
    projection_ = {};
    first_utc_seconds_ = 0.0;
    last_utc_seconds_ = 0.0;
    day_offset_seconds_ = 0.0;
  }

  // This function projects a fix at (utc_seconds, latitude_deg, longitude_deg)
  [[nodiscard]] std::optional<GnssFix> ProjectFix(double utc_seconds,
                                                  double latitude_deg,
                                                  double longitude_deg) {
    if (!std::isfinite(utc_seconds) || utc_seconds < 0.0 || utc_seconds >= internal::kSecondsPerDay)
    {
      return std::nullopt;
    }
    if (!std::isfinite(latitude_deg) || latitude_deg < -90.0 ||
        latitude_deg > 90.0 || !std::isfinite(longitude_deg) ||
        longitude_deg < -180.0 || longitude_deg > 180.0) {
      return std::nullopt;
    }

    if (!has_origin_)
    {
      projection_ = LocalProjection::FromDegrees(
          {.lat = latitude_deg, .lon = longitude_deg});
      first_utc_seconds_ = utc_seconds;
      last_utc_seconds_ = utc_seconds;
      day_offset_seconds_ = 0.0;
      has_origin_ = true;
      return GnssFix{.t = 0.0, .east = 0.0, .north = 0.0};
    }

    if ((last_utc_seconds_ - utc_seconds) > internal::kHalfDaySeconds)
    {
      day_offset_seconds_ += internal::kSecondsPerDay;
    }
    last_utc_seconds_ = utc_seconds;

    const double t = (utc_seconds + day_offset_seconds_) - first_utc_seconds_;
    const LocalCoordinates local =
        projection_.Project({.lat = latitude_deg, .lon = longitude_deg});
    return GnssFix{.t = t, .east = local.east, .north = local.north};
  }

  [[nodiscard]] std::optional<GnssFix> Push(const GgaSentence& gga)
  {
    if (gga.fix_quality <= 0)
    {
      return std::nullopt;
    }
    return ProjectFix(gga.utc_seconds, gga.latitude_deg, gga.longitude_deg);
  }

  [[nodiscard]] std::optional<GnssFix> Push(const RmcSentence& rmc)
  {
    if (rmc.status != 'A')
    {
      return std::nullopt;
    }
    return ProjectFix(rmc.utc_seconds, rmc.latitude_deg, rmc.longitude_deg);
  }

  // This function parses a framed NMEA sentence body (GGA or RMC) and projects valid fixes.
  [[nodiscard]] std::optional<GnssFix> PushSentence(std::string_view sentence) {
    const std::optional<NmeaFields> fields = SplitFields(sentence, ',');
    if (!fields.has_value())
    {
      return std::nullopt;
    }
    const std::string_view tag = fields->field(0);
    if (internal::IsSentenceType(tag, "GGA"))
    {
      const std::optional<GgaSentence> gga = ParseGga(*fields);
      return gga.has_value() ? Push(*gga) : std::nullopt;
    }
    if (internal::IsSentenceType(tag, "RMC"))
    {
      const std::optional<RmcSentence> rmc = ParseRmc(*fields);
      return rmc.has_value() ? Push(*rmc) : std::nullopt;
    }
    return std::nullopt;
  }

 private:
  bool has_origin_ = false;
  LocalProjection projection_;
  double first_utc_seconds_ = 0.0;
  double last_utc_seconds_ = 0.0;
  double day_offset_seconds_ = 0.0;
};

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_IO_NMEA_NMEA_SENTENCES_H_
