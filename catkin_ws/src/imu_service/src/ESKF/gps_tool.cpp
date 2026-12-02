//
// Created by meng on 2021/2/19.
//
#include "ESKF/common_tool.h"
#include "ESKF/gps_tool.h"
#include "map/transformer.h"

#include <iostream>
#include <fstream>

bool GPSTool::ReadGPSData(const std::string &path, std::deque<GPSData> &gps_data_buf, int skip_rows) {
    RCLCPP_INFO(logger, "start ReadGPSData, path: %s", path.c_str());
    std::ifstream fGpss;
    fGpss.open(path.c_str());

    if (!fGpss.is_open()) {
        RCLCPP_ERROR(logger, "ReadGPSData fail, path: %s", path.c_str());
        return false;
    }

    bool bGetFirst = false;
    int numcnt = 0;
    while (!fGpss.eof())
    {
        std::string s;
        getline(fGpss, s);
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
                if (cnt == 10)
                    break;
                if (ss.peek() == ',' || ss.peek() == ' ')
                    ss.ignore();
            }
            data[0] *= 1e-9;
            int status_type = data[1];
            double lon = data[2];
            double lat = data[3];
            double alt = data[4];
            double std_x = data[5];
            double std_y = data[6];
            double std_z = data[7];

            GPSData gps_data;
            gps_data.timestamp = data[0];
            gps_data.status_type = status_type;
            gps_data.lla << lon, lat, alt;
            gps_data.std << std_x, std_y, std_z;

            if (!bGetFirst) {
                Transformer::Instance()->SetWgsAnchor(gps_data.lla);
                bGetFirst = true;
            }
            Eigen::Vector3d enu = Transformer::Instance()->Wgs2Enu(gps_data.lla);
            gps_data.ned = Eigen::Vector3d(enu.y(), enu.x(), -enu.z());
            if (numcnt % 10 == 0) {
                gps_data_buf.emplace_back(gps_data);
            }
            numcnt++;
            // RCLCPP_INFO(logger, "gps ts: %lf,status: %d, lla: %f, %f, %f, std: %f, %f, %f",gps_data.timestamp, status_type, lon, lat, alt, std_x, std_y, std_z);
        }
    }

    RCLCPP_INFO(logger, "finish ReadGPSData, size: %ld", gps_data_buf.size());


    return true;
}

Eigen::Vector3d GPSTool::Ned2Wgs(const Eigen::Vector3d& ned) {
    auto enu = Eigen::Vector3d(ned.y(), ned.x(), -ned.z());
    auto lla = Transformer::Instance()->Enu2Wgs(enu);
    return lla;
}
