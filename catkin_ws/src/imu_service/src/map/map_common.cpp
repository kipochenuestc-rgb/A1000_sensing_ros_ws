#include <map/map_common.h>

namespace {
constexpr double RE_WGS84 = 6378137.0;              // earth semimajor axis (WGS84) (m)
constexpr double FE_WGS84 = (1.0 / 298.257223563);  // earth flattening (WGS84)
constexpr double E2_WGS84 = (FE_WGS84 * (2.0 - FE_WGS84));

constexpr double DegreesToRadians(double deg) {
  return (deg * M_PI / 180);
}
constexpr double RadiansToDegrees(double rad) {
  return ((rad)*180 / M_PI);
}
}  // namespace

// Converts ECEF coordinates in meters to lat/long in degrees
void EcefToWgs(const double x, const double y, const double z, double* lat_deg, double* lng_deg,
               double* alt) {
  double r2 = x * x + y * y;
  double zz, zk;
  double v = RE_WGS84;

  for (zz = z, zk = 0.0; fabs(zz - zk) >= 1E-4;) {
    zk = zz;
    double sinp = zz / sqrt(r2 + zz * zz);
    v = RE_WGS84 / sqrt(1.0 - E2_WGS84 * sinp * sinp);
    zz = z + v * E2_WGS84 * sinp;
  }
  *lat_deg =
      RadiansToDegrees(r2 > 1E-12 ? atan(zz / sqrt(r2)) : (z > 0.0 ? M_PI / 2.0 : -M_PI / 2.0));
  *lng_deg = RadiansToDegrees(r2 > 1E-12 ? atan2(y, x) : 0.0);
  *alt = sqrt(r2 + zz * zz) - v;
}

// Converts lat long (in degrees) to ECEF coordinates in meters
void WgsToEcef(const double lat_deg, const double lng_deg, const double alt, double* x, double* y,
               double* z) {
  // Convert to radians.
  double lat = DegreesToRadians(lat_deg);
  double lng = DegreesToRadians(lng_deg);

  double n = RE_WGS84 / sqrt(1 - E2_WGS84 * sin(lat) * sin(lat));

  *x = (n + alt) * cos(lat) * cos(lng);
  *y = (n + alt) * cos(lat) * sin(lng);
  *z = (n * (1 - E2_WGS84) + alt) * sin(lat);
}

bool OutOfChina(const Eigen::Vector3d& wgs) {
  return !(wgs(0) > 73.66 && wgs(0) < 135.05 && wgs(1) > 3.86 && wgs(1) < 53.55);
}

double TransformLatitude(const double lng, const double lat) {
  double ret = -100.0 + 2.0 * lng + 3.0 * lat + 0.2 * lat * lat + 0.1 * lng * lat +
               0.2 * std::sqrt(std::abs(lng));
  ret += (20.0 * std::sin(6.0 * lng * M_PI) + 20.0 * std::sin(2.0 * lng * M_PI)) * 2.0 / 3.0;
  ret += (20.0 * std::sin(lat * M_PI) + 40.0 * std::sin(lat / 3.0 * M_PI)) * 2.0 / 3.0;
  ret += (160.0 * std::sin(lat / 12.0 * M_PI) + 320 * std::sin(lat * M_PI / 30.0)) * 2.0 / 3.0;
  return ret;
}

double TransformLongitudee(const double lng, const double lat) {
  double ret =
      300.0 + lng + 2.0 * lat + 0.1 * lng * lng + 0.1 * lng * lat + 0.1 * std::sqrt(std::fabs(lng));
  ret += (20.0 * std::sin(6.0 * lng * M_PI) + 20.0 * std::sin(2.0 * lng * M_PI)) * 2.0 / 3.0;
  ret += (20.0 * std::sin(lng * M_PI) + 40.0 * std::sin(lng / 3.0 * M_PI)) * 2.0 / 3.0;
  ret += (150.0 * std::sin(lng / 12.0 * M_PI) + 300.0 * std::sin(lng / 30.0 * M_PI)) * 2.0 / 3.0;
  return ret;
}

void Transform(double& lng, double& lat) {
  static const double a = 6378245.0;
  static const double ee = 0.00669342162296594323;
  auto trans_lat = TransformLatitude(lng - 105.0, lat - 35.0);
  auto trans_lng = TransformLongitudee(lng - 105.0, lat - 35.0);
  const auto radlat = lat / 180.0 * M_PI;
  auto magic = std::sin(radlat);
  magic = 1 - ee * magic * magic;
  const auto sqrtmagic = std::sqrt(magic);
  trans_lat = (trans_lat * 180.0) / ((a * (1 - ee)) / (magic * sqrtmagic) * M_PI);
  trans_lng = (trans_lng * 180.0) / (a / sqrtmagic * std::cos(radlat) * M_PI);
  lat += trans_lat;
  lng += trans_lng;
}

Eigen::Vector3d Wgs2Gcj(const Eigen::Vector3d& wgs) {
  if (OutOfChina(wgs)) {
    return wgs;
  }

  Eigen::Vector3d gcj = wgs;
  Transform(gcj(0), gcj(1));
  return gcj;
}

Eigen::Vector3d Gcj2Wgs(const Eigen::Vector3d& gcj) {
  if (OutOfChina(gcj)) {
    return gcj;
  }

  Eigen::Vector3d wgs = gcj;
  Transform(wgs(0), wgs(1));
  wgs(1) = gcj(1) * 2 - wgs(1);
  wgs(0) = gcj(0) * 2 - wgs(0);
  wgs(2) = gcj(2);
  return wgs;
}

