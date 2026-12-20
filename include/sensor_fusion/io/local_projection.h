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

  static LocalProjection FromRadians(double origin_lat_rad,
                                     double origin_lon_rad) {
    LocalProjection projection;
    projection.origin_lat_rad_ = origin_lat_rad;
    projection.origin_lon_rad_ = origin_lon_rad;
    projection.east_scale_ = kEarthRadiusM * std::cos(origin_lat_rad);
    return projection;
  }

  static LocalProjection FromDegrees(double origin_lat_deg,
                                     double origin_lon_deg) {
    return FromRadians(internal::Radians(origin_lat_deg),
                       internal::Radians(origin_lon_deg));
  }

  // Projects coordinates already converted to radians. Callers that pre-round
  // degree arrays (like KittiScenario()) use this so a compiler cannot fuse
  // Radians() with the subtraction and drift from numpy.
  [[nodiscard]] LocalCoordinates ProjectRadians(double lat_rad,
                                                double lon_rad) const {
    const double east = (lon_rad == origin_lon_rad_)
                            ? 0.0
                            : east_scale_ * (lon_rad - origin_lon_rad_);
    const double north = (lat_rad == origin_lat_rad_)
                             ? 0.0
                             : kEarthRadiusM * (lat_rad - origin_lat_rad_);
    return {.east = east, .north = north};
  }

  [[nodiscard]] LocalCoordinates Project(double lat_deg,
                                         double lon_deg) const {
    return ProjectRadians(internal::Radians(lat_deg),
                          internal::Radians(lon_deg));
  }

 private:
  double origin_lat_rad_ = 0.0;
  double origin_lon_rad_ = 0.0;
  double east_scale_ = 0.0;
};

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_IO_LOCAL_PROJECTION_H_
