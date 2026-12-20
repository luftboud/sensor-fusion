#ifndef SENSOR_FUSION_IO_LOCAL_PROJECTION_H_
#define SENSOR_FUSION_IO_LOCAL_PROJECTION_H_

#include <cmath>
#include <numbers>

namespace sensor_fusion {

// Equatorial radius of WGS-84 (m), the radius ref_ekf.py uses.
inline constexpr double kEarthRadiusM = 6378137.0;

namespace internal {

// numpy.radians() multiplies by pi / 180 as one constant. degrees * pi / 180
// rounds twice and can differ in the last bit.
inline double Radians(double degrees)
{
  constexpr double kRadiansPerDegree = std::numbers::pi / 180.0;
  return degrees * kRadiansPerDegree;
}

}  // namespace internal

// Geodetic position in radians (latitude, longitude).
struct GeodeticRadians
{
  double lat = 0.0;
  double lon = 0.0;
};

// Geodetic position in degrees (latitude, longitude).
struct GeodeticDegrees
{
  double lat = 0.0;
  double lon = 0.0;
};

// Local flat-earth position in metres, east and north of an origin.
struct LocalCoordinates
{
  double east = 0.0;
  double north = 0.0;
};

// Flat-earth projection around a reference (origin_lat_deg, origin_lon_deg),
// matching KittiScenario():
//   east  = R * cos(lat0) * (lon - lon0)
//   north = R * (lat - lat0)
// with the angles in radians and R = kEarthRadiusM.
class LocalProjection
{
 public:
  LocalProjection() = default;

  static LocalProjection FromRadians(GeodeticRadians origin) {
    LocalProjection projection;
    projection.origin_lat_rad_ = origin.lat;
    projection.origin_lon_rad_ = origin.lon;
    projection.east_scale_ = kEarthRadiusM * std::cos(origin.lat);
    return projection;
  }

  static LocalProjection FromDegrees(GeodeticDegrees origin) {
    return FromRadians({.lat = internal::Radians(origin.lat),
                        .lon = internal::Radians(origin.lon)});
  }

  // Projects coordinates already converted to radians. Callers that pre-round
  // degree arrays (like KittiScenario()) use this so a compiler cannot fuse
  // Radians() with the subtraction and drift from numpy.
  [[nodiscard]] LocalCoordinates ProjectRadians(GeodeticRadians point) const {
    const double east = (point.lon == origin_lon_rad_)
                            ? 0.0
                            : east_scale_ * (point.lon - origin_lon_rad_);
    const double north = (point.lat == origin_lat_rad_)
                             ? 0.0
                             : kEarthRadiusM * (point.lat - origin_lat_rad_);
    return {.east = east, .north = north};
  }

  [[nodiscard]] LocalCoordinates Project(GeodeticDegrees point) const {
    return ProjectRadians({.lat = internal::Radians(point.lat),
                           .lon = internal::Radians(point.lon)});
  }

 private:
  double origin_lat_rad_ = 0.0;
  double origin_lon_rad_ = 0.0;
  double east_scale_ = 0.0;
};

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_IO_LOCAL_PROJECTION_H_
