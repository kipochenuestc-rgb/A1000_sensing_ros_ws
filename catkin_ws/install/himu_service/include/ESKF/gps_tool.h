//
// Created by meng on 2021/2/19.
//

#ifndef GPS_IMU_FUSION_GPS_TOOL_H
#define GPS_IMU_FUSION_GPS_TOOL_H

#include "ESKF/gps_data.h"

#include <deque>
#include <vector>

class GPSTool {
public:
    GPSTool() = default;

    bool ReadGPSData(const std::string &path, std::deque<GPSData> &gps_data_vec, int skip_rows = 1);

    Eigen::Vector3d Ned2Wgs(const Eigen::Vector3d& ned);

private:
    Eigen::Vector3d anchor_;
};

#endif //GPS_IMU_FUSION_GPS_TOOL_H
