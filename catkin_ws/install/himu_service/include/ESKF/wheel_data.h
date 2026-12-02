//
// Created by meng on 2021/2/19.
//

#ifndef __WHEEL_DATA_H__
#define __WHEEL_DATA_H__
#include <memory>
#include <eigen3/Eigen/Core>

class WHEELData {
public:
    WHEELData() = default;

    double timestamp = 0.0;
    int64_t total_tick_l;
    int64_t total_tick_r;
    float left_rpm;
    float right_rpm;
    float spd;
    float rad_wheel = 0.0;
    uint8_t gear;
    float y_spd;

    Eigen::Matrix3d cov = Eigen::Matrix3d::Identity();  // Covariance in m^2.
};
using WheelDataPtr = std::shared_ptr<WHEELData>;

#endif //__WHEEL_DATA_H__
