//
// Created by meng on 2021/2/19.
//

#ifndef GPS_IMU_FUSION_IMU_TOOL_H
#define GPS_IMU_FUSION_IMU_TOOL_H

#include "ESKF/imu_data.h"

#include <vector>
#include <deque>

enum ImuType {
    ASENING = 1,
    HASCO = 2
};

class IMUTool {
public:
    IMUTool(ImuType ty);
    bool ReadIMUData(const std::string &path,
                            std::deque<IMUData> &imu_data_buff,
                            const int skip_rows = 1);

    ImuType type_;
};

#endif //GPS_IMU_FUSION_IMU_TOOL_H
