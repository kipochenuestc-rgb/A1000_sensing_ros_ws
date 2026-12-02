#include <map/transformer.h>
#include <map/map_common.h>

Transformer::Transformer()
{
}

Transformer* Transformer::Instance() {
  static Transformer instance;
  return &instance;
}

void Transformer::SetEcefAnchor(const Eigen::Vector3d& ecef) {
  anchor_ = ecef;
  double lon = 0.0, lat = 0.0, alt = 0.0;
  EcefToWgs(ecef(0), ecef(1), ecef(2), &lat, &lon, &alt);

  ecef2enu_ = Ecef2EnuRotation(lon, lat);
}

void Transformer::SetWgsAnchor(const Eigen::Vector3d& wgs) {
  double ecef_x = 0.0, ecef_y = 0.0, ecef_z = 0.0;
  WgsToEcef(wgs(1), wgs(0), wgs(2), &ecef_x, &ecef_y, &ecef_z);
  anchor_ = Eigen::Vector3d(ecef_x, ecef_y, ecef_z);
  wgs_anchor_ = wgs;
  ecef2enu_ = Ecef2EnuRotation(wgs(0), wgs(1));
}

Eigen::Matrix4d Transformer::GetAnchor(void) const {
  Eigen::Matrix4d anchor = Eigen::Matrix4d::Identity();
  anchor.block<3, 1>(0, 3) = anchor_;
  anchor.block<3, 3>(0, 0) = ecef2enu_;

  return anchor;
}

Eigen::Vector3d Transformer::GetWgsAnchor(void) const{
  return wgs_anchor_;
}

Eigen::Matrix3d Transformer::Ecef2EnuRotation(const double& lon, const double& lat) {
  const double cos_lat = std::cos(lat * M_PI / 180);
  const double sin_lat = std::sin(lat * M_PI / 180);
  const double cos_lon = std::cos(lon * M_PI / 180);
  const double sin_lon = std::sin(lon * M_PI / 180);

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  R << -sin_lon, -sin_lat * cos_lon, cos_lat * cos_lon, cos_lon, -sin_lat * sin_lon,
      cos_lat * sin_lon, 0.0, cos_lat, sin_lat;
  return R;
}

Eigen::Vector3d Transformer::Ecef2Enu(const Eigen::Vector3d& ecef) const {
  return ecef2enu_.transpose() * (ecef - anchor_);
}

Eigen::Vector3d Transformer::Wgs2Enu(const Eigen::Vector3d& wgs) const {
  double ecef_x = 0.0, ecef_y = 0.0, ecef_z = 0.0;
  WgsToEcef(wgs(1), wgs(0), wgs(2), &ecef_x, &ecef_y, &ecef_z);
  return ecef2enu_.transpose() * (Eigen::Vector3d(ecef_x, ecef_y, ecef_z) - anchor_);
}

Eigen::Vector3d Transformer::Enu2Wgs(const Eigen::Vector3d& enu) const {
  double lon = 0.0, lat = 0.0, alt = 0.0;
  Eigen::Vector3d ecef = ecef2enu_ * enu + anchor_;
  EcefToWgs(ecef(0), ecef(1), ecef(2), &lat, &lon, &alt);
  return Eigen::Vector3d(lon, lat, alt);
}

