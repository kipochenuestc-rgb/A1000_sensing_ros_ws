
#include "ESKF/common_tool.h"
#include "ESKF/imu_tool.h"


#include <fstream>
#include <iostream>

IMUTool::IMUTool(ImuType ty) {
    type_ = ty;
}

bool IMUTool::ReadIMUData(const std::string &path, std::deque<IMUData> &imu_data_buff, const int skip_rows) {
    RCLCPP_INFO(logger, "start ReadIMUData, path: %s", path.c_str());
    std::ifstream fImus;
    fImus.open(path.c_str());

    while (!fImus.eof())
    {
        std::string s;
        getline(fImus, s);
        if (!s.empty())
        {
            char c = s.at(0);
            if (c < '0' || c > '9')
                continue;

            std::stringstream ss;
            ss << s;
            double tmpd;
            int cnt = 0;
            double data[10];    // timestamp, wx,wy,wz, ax,ay,az
            while (ss >> tmpd)
            {
                data[cnt] = tmpd;
                cnt++;
                if (cnt == 7)
                    break;
                if (ss.peek() == ',' || ss.peek() == ' ')
                    ss.ignore();
            }
            data[0] *= 1e-9;
            double gyr_x, gyr_y, gyr_z, acc_x, acc_y, acc_z;
            if (type_ != 2) {
                gyr_x = data[1] * M_PI / 180.0;
                gyr_y = data[2] * M_PI / 180.0;
                gyr_z = data[3] * M_PI / 180.0;
                acc_x = data[4] * G_m_s2;
                acc_y = data[5] * G_m_s2;
                acc_z = data[6] * G_m_s2;
            } else {
                gyr_x = data[1];
                gyr_y = data[2] * -1.0;
                gyr_z = data[3] * -1.0;
                acc_x = data[4];
                acc_y = data[5] * -1.0;
                acc_z = data[6] * -1.0;
            }

            IMUData imu_data;
            imu_data.timestamp = data[0];
            imu_data.angle_velocity << gyr_x, gyr_y, gyr_z;
            imu_data.linear_accel << acc_x, acc_y, acc_z;

            imu_data_buff.emplace_back(imu_data);
            // RCLCPP_INFO(logger, "imu ts: %lf, gyr: %f, %f, %f, acc: %f, %f, %f",imu_data.timestamp, gyr_x, gyr_y, gyr_z, acc_x, acc_y, acc_z);
        }
    }

    RCLCPP_INFO(logger, "finish ReadIMUData, size: %ld", imu_data_buff.size());
    return true;
}