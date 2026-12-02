
#pragma once

#include "Eigen/Core"


void EcefToWgs(const double x, const double y, const double z, double* lat_deg, double* lng_deg,
               double* alt);

void WgsToEcef(const double lat_deg, const double lng_deg, const double alt, double* x, double* y,
               double* z);

Eigen::Vector3d Wgs2Gcj(const Eigen::Vector3d& wgs);

Eigen::Vector3d Gcj2Wgs(const Eigen::Vector3d& gcj);

