

#pragma once
#include "Eigen/Core"

class Transformer {
 public:
  static Transformer* Instance();

  void SetEcefAnchor(const Eigen::Vector3d& ecef);
  void SetWgsAnchor(const Eigen::Vector3d& wgs);
  Eigen::Matrix4d GetAnchor(void) const;
  Eigen::Vector3d GetWgsAnchor(void) const;
  Eigen::Vector3d Ecef2Enu(const Eigen::Vector3d& ecef) const;
  Eigen::Vector3d Wgs2Enu(const Eigen::Vector3d& wgs) const;
  Eigen::Vector3d Enu2Wgs(const Eigen::Vector3d& enu) const;

  static Eigen::Matrix3d Ecef2EnuRotation(const double& lon, const double& lat);
 private:
  Transformer(const Transformer&) = delete;
  Transformer& operator=(const Transformer&) = delete;
  Transformer();
  ~Transformer() = default;

  Eigen::Matrix3d ecef2enu_;
  Eigen::Vector3d anchor_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d wgs_anchor_ = Eigen::Vector3d::Zero();
};
