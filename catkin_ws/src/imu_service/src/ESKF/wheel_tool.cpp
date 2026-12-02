
#include "ESKF/common_tool.h"
#include "ESKF/wheel_tool.h"

#include <fstream>
#include <iostream>

WheelTool::WheelTool(double radius, double distance) {
    wheel_radius = radius;
    wheel_distance = distance;
}

bool WheelTool::ReadWheelData(const std::string &path, std::deque<WHEELData> &wheel_data_buff, const int skip_rows) {
    RCLCPP_INFO(logger, "start ReadWheelData, path: %s", path.c_str());
    std::ifstream fWheels;
    fWheels.open(path.c_str());

    int wheel_cnt = 0;
    while (!fWheels.eof())
    {
        std::string s;
        getline(fWheels, s);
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
                if (cnt == 9)
                    break;
                if (ss.peek() == ',' || ss.peek() == ' ')
                    ss.ignore();
            }
            data[0] *= 1e-9;
            int64_t left_wheel_pulse = data[1];
            int64_t right_wheel_pulse = data[2];
            int left_rpm = data[3];
            int right_rpm = data[4];
            float speed = data[5] * 0.001;

            WHEELData wheel_data;
            wheel_data.timestamp = data[0];
            wheel_data.total_tick_l = left_wheel_pulse;
            wheel_data.total_tick_r = right_wheel_pulse;
            wheel_data.left_rpm = left_rpm / 60.0 * 2 * M_PI * wheel_radius;
            wheel_data.right_rpm = right_rpm / 60.0 * 2 * M_PI * wheel_radius;
            wheel_data.spd = speed;
            wheel_data.cov = Eigen::Matrix3d::Identity();   // 0.01 m/s2
            wheel_data.cov(0, 0) = 0.04;   // 0.04 m/s2
            wheel_data.cov(1, 1) = 0.012;   // 0.01 m/s
            wheel_data.cov(2, 2) = 0.0025;   // 0.01 m/s

            wheel_data_buff.emplace_back(wheel_data);
            // RCLCPP_INFO(logger, "wheel ts: %lf, rpm: %d, %d",wheel_data.timestamp, left_rpm, right_rpm);
        }
    }
    RCLCPP_INFO(logger, "finish ReadWheelData, size: %ld", wheel_data_buff.size());

    return true;
}