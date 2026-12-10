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

  static LocalProjection FromDegrees(double origin_lat_deg,
                                     double origin_lon_deg) {
    LocalProjection projection;
    projection.origin_lat_deg_ = origin_lat_deg;
    projection.origin_lon_deg_ = origin_lon_deg;
    projection.origin_lat_rad_ = internal::Radians(origin_lat_deg);
    projection.origin_lon_rad_ = internal::Radians(origin_lon_deg);
    projection.east_scale_     = kEarthRadiusM * std::cos(projection.origin_lat_rad_);
    return projection;
  }

  [[nodiscard]] LocalCoordinates Project(double lat_deg,
                                         double lon_deg) const {
    const double lat_rad = internal::Radians(lat_deg);
    const double lon_rad = internal::Radians(lon_deg);
    const double east = (lon_deg == origin_lon_deg_) ? 0.0 : east_scale_ * (lon_rad - origin_lon_rad_);
    const double north = (lat_deg == origin_lat_deg_) ? 0.0 : kEarthRadiusM * (lat_rad - origin_lat_rad_);
    return {.east = east, .north = north};
  }

 private:
  double origin_lat_deg_ = 0.0;
  double origin_lon_deg_ = 0.0;
  double origin_lat_rad_ = 0.0;
  double origin_lon_rad_ = 0.0;
  double east_scale_ = 0.0;
};

}  // namespace sensor_fusion

#endif  // SENSOR_FUSION_IO_LOCAL_PROJECTION_H_
