//
// Created by meng on 2021/2/19.
//

#ifndef __IMU_DATA_H__
#define __IMU_DATA_H__
#include <memory>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>

class IMUData {
public:
    IMUData() = default;

    double timestamp = 0.0;
    Eigen::Vector3d linear_accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d angle_velocity = Eigen::Vector3d::Zero();

    // Eigen::Vector3d true_linear_accel = Eigen::Vector3d::Zero();
    // Eigen::Vector3d true_angle_velocity = Eigen::Vector3d::Zero();

    // Eigen::Quaterniond true_q_enu = Eigen::Quaterniond::Identity();
    // Eigen::Vector3d true_t_enu = Eigen::Vector3d::Zero();
};
using ImuDataPtr = std::shared_ptr<IMUData>;

#endif //__IMU_DATA_H__
