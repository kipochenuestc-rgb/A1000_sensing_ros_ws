//
// Created by meng on 2021/2/19.
//

#ifndef __GPS_DATA_H__
#define __GPS_DATA_H__

#include <memory>
#include <eigen3/Eigen/Core>

class GPSData {
public:
    GPSData() = default;

    double timestamp = 0.0;
    Eigen::Vector3d lla = Eigen::Vector3d::Zero(); // LLA  unit: degree
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero(); // m/s
    Eigen::Vector3d ned = Eigen::Vector3d::Zero(); // NED
    int status_type = 0;
    Eigen::Vector3d std = Eigen::Vector3d::Zero();
};
using GpsPositionDataPtr = std::shared_ptr<GPSData>;

#endif //__GPS_DATA_H__
