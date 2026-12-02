//
// Created by meng on 2021/2/19.
//

#ifndef GPS_IMU_FUSION_WHEEL_TOOL_H
#define GPS_IMU_FUSION_WHEEL_TOOL_H

#include "ESKF/wheel_data.h"

#include <vector>
#include <deque>

class WheelTool {
public:
    WheelTool(double radius, double distance);

    bool ReadWheelData(const std::string &path,
                            std::deque<WHEELData> &wheel_data_buff,
                            const int skip_rows = 1);

    double wheel_radius;
    double wheel_distance;
};

#endif //GPS_IMU_FUSION_WHEEL_TOOL_H
