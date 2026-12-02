#include <iostream>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <vector>
#include <string.h>
#include <math.h>
#include "lidar_service.hpp"
#include "../lib/lidar_service_algo.hpp"

bool HascoLidar::init(void)
{
    std::vector<std::vector<std::string>> strArray_;
    std::ifstream inFile(calibration_file, std::ios::in);
    if (!inFile.is_open()) {  
        RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1001 can't open file: %s", calibration_file.c_str());
        return false;
    }  
    std::string lineStr;
    while (getline(inFile, lineStr))
    {
        std::stringstream ss(lineStr);
        std::string str;
        std::vector<std::string> lineArray;
        while (getline(ss, str, ','))
        {
            lineArray.push_back(str);
        }
        strArray_.push_back(lineArray);
    }
    const size_t expected_rows = static_cast<size_t>(pixel_row) * static_cast<size_t>(pixel_col);
    if (strArray_.size() < expected_rows + 10)
    {
        RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"),
                     "lidar_service: CODE:1001 calibration file size mismatch, file lines=%zu, expected at least=%zu for pixel_row=%u pixel_col=%u",
                     strArray_.size(), expected_rows + 10, pixel_row, pixel_col);
        return false;
    }
    for (uint8_t i = 0; i < 1; i++)
    {
        for (uint16_t m = 0; m < pixel_row; m++)
        {
            for (uint16_t n = 0; n < pixel_col; n++)
            { 
                const size_t row_index = 10 + i * expected_rows + static_cast<size_t>(m) * pixel_col + n;
                if (strArray_[row_index].size() < 5)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"),
                                 "lidar_service: CODE:1001 calibration row format error at row_index=%zu", row_index);
                    return false;
                }
                calibration_x[i][m][n] = std::stof(strArray_[row_index][2]);
                calibration_y[i][m][n] = std::stof(strArray_[row_index][3]);
                calibration_z[i][m][n] = std::stof(strArray_[row_index][4]);
            }
        }
    }

    if(if_use_config_packets == true)
    {
      int16_t sockfd = create_socket(config_port);
      rclcpp::Time now = clock->now();
      int64_t socket_timeout = now.nanoseconds();
      int64_t socket_len_error = now.nanoseconds();
      struct sockaddr_in client_addr;
      socklen_t client_len = sizeof(client_addr);
      rclcpp::Time start_time = clock->now();
      while (true)
      {
        int16_t ret = 0;
        uint8_t packet_data[256] = {0};
        ret = recvfrom(sockfd, packet_data, sizeof(packet_data), 0, (struct sockaddr*)&client_addr, &client_len);
        if (ret == config_packet_length)
        {
          now = clock->now();
          socket_timeout = now.nanoseconds();
          socket_len_error = now.nanoseconds();
          precision_mode = packet_data[precision_mode_index] & 0x01;
          sample_mode = packet_data[sample_mode_index] * packet_data[sample_mode_index + 1];
          if(sample_mode == 0) 
          {
            sample_mode = 1;
          }
          point_num_in_packet_length = 96 / sample_mode;
          RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: precision_mode: %d", (uint16_t)precision_mode);
          RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: sample_mode: %d", (uint16_t)sample_mode);
          char ip_str[INET_ADDRSTRLEN];
          inet_ntop(AF_INET, &(client_addr.sin_addr), ip_str, INET_ADDRSTRLEN);
          std::string ip_to_string(ip_str);
          RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: lidar ip: %s", ip_to_string.c_str());
          break;
        }
        else if (ret > 0)
        {
          now = clock->now();
          if((now.nanoseconds() - socket_len_error) > FAULT_PERIOD_TH) {
            RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1002 config packets length is error. ret: %d", ret);
            socket_len_error = now.nanoseconds();
          }
          socket_timeout = now.nanoseconds();
        }
        else
        {
          now = clock->now();
          if((now.nanoseconds() - socket_timeout) > FAULT_PERIOD_TH) {
            RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1003 fail to receive config socket");
            socket_timeout = now.nanoseconds();
          }
          socket_len_error = now.nanoseconds();
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        now = clock->now();
        if(now.seconds() - start_time.seconds() > 30)
        {
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: config socket timeout");
          safe_close_sockt(sockfd);
          return false;
        }
      }
      safe_close_sockt(sockfd);
    } 
    else 
    {
      point_num_in_packet_length = point_num_in_packet_length_defined;
      precision_mode = precision_mode_defined;
    }
    return true;
}

int16_t HascoLidar::safe_close_sockt(int16_t sockfd)
{
  if (sockfd > 0)
  {
    close(sockfd);
    sockfd = -1;
  } 
  return sockfd;
}

int16_t HascoLidar::create_socket(uint32_t port)
{
  int16_t sockfd = -1;

  struct sockaddr_in servaddr;

  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: Start Receive UDP: %d", port);

  sockfd = safe_close_sockt(sockfd);

  if ((sockfd = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: Create Socket Error: %d", port);
    return -1;
  }


  memset(&servaddr, 0, sizeof(servaddr));
  servaddr.sin_family = AF_INET;
  servaddr.sin_port = htons(port);
  servaddr.sin_addr.s_addr = INADDR_ANY;

  struct timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 200;
  setsockopt(sockfd, SOL_SOCKET, SO_RCVTIMEO, (const char *)&tv, sizeof(struct timeval));

  if (bind(sockfd, (struct sockaddr *)&servaddr, sizeof(servaddr)) < 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: Bind Socket Error: %d", port);
    sockfd = safe_close_sockt(sockfd);
    return -2;
  }

  return sockfd;
}



void HascoLidar::get_raw_data(uint8_t packet_data[],RawPacketInfo *packet_info) {
    // uint32_t protocol_version = ((uint32_t)packet_data[44 - INDEX_OFFSET] << 16) + ((uint32_t)packet_data[45 - INDEX_OFFSET] << 8) + (uint32_t)packet_data[46 - INDEX_OFFSET];
    // uint32_t lidar_mode = ((uint16_t)packet_data[47 - INDEX_OFFSET] << 8) + (uint16_t)packet_data[48 - INDEX_OFFSET];
    // packet_info->lidar_mode = lidar_mode;
    //  uint8_t frame_flag = packet_data[50 - INDEX_OFFSET];
    uint32_t frame_num = ((uint32_t)packet_data[9] << 16) + ((uint32_t)packet_data[10] << 8) + (uint32_t)packet_data[11];
    packet_info->frame_num = frame_num;
    uint16_t sub_frame_num = ((uint16_t)packet_data[12] << 8) + (uint16_t)packet_data[13];
    packet_info->sub_frame_num = sub_frame_num;
    uint8_t return_mode = packet_data[14];
    packet_info->return_mode = return_mode;
    uint8_t dist_unit = packet_data[15];
    packet_info->dist_unit = dist_unit;

    // uint8_t state_flag = packet_data[58 - INDEX_OFFSET];

    // uint8_t factory_info = packet_data[59 - INDEX_OFFSET];
    // packet_info->factory_info = factory_info;
    for (uint8_t i = 0; i < point_num_in_packet_length; i++)
    {
        uint16_t delta_i = i * 8;
        uint8_t pixel_column = packet_data[25 + delta_i];
        packet_info->point_data[i].pixel_column = pixel_column;
        uint8_t pixel_row = packet_data[24 + delta_i];
        packet_info->point_data[i].pixel_row = pixel_row;
        uint8_t reflectivity = packet_data[26 + delta_i];
        packet_info->point_data[i].reflectivity = reflectivity;
        // uint8_t noise = packet_data[27 + delta_i] & 0xFC;
        // packet_info->point_data[i].noise = noise;
        uint16_t radius = ((uint16_t)packet_data[28 + delta_i] << 8) + (uint16_t)packet_data[29 + delta_i];
        packet_info->point_data[i].radius = radius;
        // uint16_t intensity = ((uint16_t)packet_data[30 + delta_i] << 5) + (uint16_t)(packet_data[31 + delta_i] & 0xF8);
        // packet_info->point_data[i].intensity = intensity * 8;
        // uint8_t confidence =  ((packet_data[31 + delta_i] & 0x07) << 2) + (packet_data[27 + delta_i] & 0x03);
        // packet_info->point_data[i].confidence = confidence;
    }
    uint16_t start_pos = 68 + point_num_in_packet_length * 8;
    uint64_t time_stamp1 = ((uint64_t)packet_data[start_pos - INDEX_OFFSET] << 40) + ((uint64_t)packet_data[start_pos + 1 - INDEX_OFFSET] << 32) + ((uint64_t)packet_data[start_pos + 2 - INDEX_OFFSET] << 24) + ((uint64_t)packet_data[start_pos + 3 - INDEX_OFFSET] << 16) + ((uint64_t)packet_data[start_pos + 4 - INDEX_OFFSET] << 8) + ((uint64_t)packet_data[start_pos + 5 - INDEX_OFFSET]);
    packet_info->time_stamp1 = time_stamp1;
    uint32_t time_stamp2 = ((uint64_t)packet_data[start_pos + 6 - INDEX_OFFSET] << 24) + ((uint64_t)packet_data[start_pos + 7 - INDEX_OFFSET] << 16) + ((uint64_t)packet_data[start_pos + 8 - INDEX_OFFSET] << 8) + ((uint64_t)packet_data[start_pos + 9 - INDEX_OFFSET]);
    packet_info->time_stamp2 = time_stamp2;
}

void HascoLidar::parse_data(RawData &frame_lidar,std::vector<double> lidar2car_array, uint16_t pixel_row_offset, uint16_t pixel_col_offset, uint16_t downsampling_row_th, uint16_t downsampling_row_factor, uint16_t downsampling_col_factor, uint16_t pixel_col_upper, uint16_t pixel_col_lower, uint16_t downsampling_from_top_row_th, PointCloud *data) {
    uint32_t point_num = 0;
    uint8_t dist_unit = frame_lidar.frame_data.packet_data[0].dist_unit;
    if (dist_unit >= 4)
    {
      tof_factor = pow(2, dist_unit);
    }
  if(if_use_algo == true)
  {
    const uint16_t IMAGE_ROWS = 168;
    const uint16_t IMAGE_COLS = 256;
    
    float pos_in[IMAGE_ROWS][IMAGE_COLS] = {0};
    uint64_t time_array[IMAGE_ROWS][IMAGE_COLS] = {0};
    uint8_t reflectivity_array[IMAGE_ROWS][IMAGE_COLS] = {0};
    uint8_t confidence_array[IMAGE_ROWS][IMAGE_COLS] = {0};
    uint16_t intensity_array[IMAGE_ROWS][IMAGE_COLS] = {0};
    for (uint16_t packet_index = 0; packet_index < (packets_num * echo_mode); packet_index++)
    {
      uint64_t ts_time_us = (uint64_t)frame_lidar.frame_data.packet_data[packet_index].time_stamp1 * 1000 * 1000 + (uint64_t)frame_lidar.frame_data.packet_data[packet_index].time_stamp2 / 1000;
      uint8_t calibration_index = 0;
      for (uint16_t i = 0; i < point_num_in_packet_length; i++)
      {
        double tof = frame_lidar.frame_data.packet_data[packet_index].point_data[i].radius;
        tof = tof / tof_factor;
        uint16_t pixel_row = frame_lidar.frame_data.packet_data[packet_index].point_data[i].pixel_row;
        uint16_t pixel_column = frame_lidar.frame_data.packet_data[packet_index].point_data[i].pixel_column;
        pos_in[pixel_row][pixel_column] = tof;
        time_array[pixel_row][pixel_column] = ts_time_us;
        reflectivity_array[pixel_row][pixel_column] = frame_lidar.frame_data.packet_data[packet_index].point_data[i].reflectivity;
        // confidence_array[pixel_row][pixel_column] = frame_lidar.frame_data.packet_data[packet_index].point_data[i].confidence;
        // intensity_array[pixel_row][pixel_column] = frame_lidar.frame_data.packet_data[packet_index].point_data[i].intensity;
      }
    }
    // float pos_out_avg[IMAGE_ROWS][IMAGE_COLS] = {0};
    float pos_out_dust[IMAGE_ROWS][IMAGE_COLS] = {0};
    float flag_out[IMAGE_ROWS][IMAGE_COLS] = {0};

    auto start_time = std::chrono::high_resolution_clock::now();
    // HascoLidarAlgo::getInstance().alogApi_Run_CalculateAverage(&pos_in[0][0], &pos_out_avg[0][0], IMAGE_ROWS, IMAGE_COLS);
    // auto end_time = std::chrono::high_resolution_clock::now();
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    // std::cout << "均值函数计算平均值处理耗时: " << duration.count() << " 微秒" << std::endl;
    
    HascoLidarAlgo::getInstance().alogApi_Run_DustFliter(&pos_in[0][0], &pos_out_dust[0][0], &flag_out[0][0],
        HascoLidarAlgo::VALID_THRESHOLD, HascoLidarAlgo::THRESHOLDS.data(), HascoLidarAlgo::DIFF_THRESHOLDS.data(),
        HascoLidarAlgo::COUNT_THRESHOLDS.data(), HascoLidarAlgo::LEFT_RIGHT_THRESHOLD, IMAGE_ROWS, IMAGE_COLS, 4);
    auto end_time1 = std::chrono::high_resolution_clock::now();
    auto duration1 = std::chrono::duration_cast<std::chrono::microseconds>(end_time1 - start_time);
    std::cout << "灰尘滤除函数处理耗时: " << duration1.count() << " 微秒" << std::endl;
    
    uint8_t calibration_index = 0;
    for(uint16_t i = 0; i < pixel_row; i++)
    {
      for(uint16_t j = 0; j < pixel_col; j++)
      {
        if(((i < downsampling_row_th) || (i > downsampling_from_top_row_th)) && ((i % downsampling_row_factor != 0) || (j % downsampling_col_factor != 0)))
        {
          continue;
        }
        if((j > pixel_col_upper) || (j < pixel_col_lower))
        {
          continue;
        }
        double Range = pos_out_dust[i][j] * sof;
        double x = Range * calibration_x[calibration_index][i][j];
        double y = Range * calibration_y[calibration_index][i][j];
        double z = -Range * calibration_z[calibration_index][i][j];
        if (Range <= min_x)
        {
          continue;
        }
        if (tf_mode == true)
        {
          data->points[point_num].x = x * lidar2car_array[0] + y * lidar2car_array[1] + z * lidar2car_array[2] + lidar2car_array[3];
          data->points[point_num].y = x * lidar2car_array[4] + y * lidar2car_array[5] + z * lidar2car_array[6] + lidar2car_array[7];
          data->points[point_num].z = x * lidar2car_array[8] + y * lidar2car_array[9] + z * lidar2car_array[10] + lidar2car_array[11];
        }
        else
        {
          data->points[point_num].x = x;
          data->points[point_num].y = y;
          data->points[point_num].z = z;
        }
        data->points[point_num].timestamp_us = time_array[i][j]; // us
        data->points[point_num].reflectivity = reflectivity_array[i][j];
        // data->points[point_num].confidence = confidence_array[i][j];
        // data->points[point_num].intensity = intensity_array[i][j];
        point_num++;
      }
    }
    data->point_num = point_num;
    data->frame_num = frame_lidar.frame_data.frame_num;
    if (point_num > 0)
    {
      data->timestamp_us = data->points[0].timestamp_us;
    }
    else
    {
      data->timestamp_us = (uint64_t)frame_lidar.frame_data.packet_data[0].time_stamp1 * 1000 * 1000 + (uint64_t)frame_lidar.frame_data.packet_data[0].time_stamp2 / 1000;
    }
  }
  else
  {
    for (uint16_t packet_index = 0; packet_index < packets_num; packet_index++)
    {
      uint64_t ts_time_us = (uint64_t)frame_lidar.frame_data.packet_data[packet_index].time_stamp1 * 1000 * 1000 + (uint64_t)frame_lidar.frame_data.packet_data[packet_index].time_stamp2 / 1000;
      uint8_t calibration_index = 0;
      for (uint16_t i = 0; i < point_num_in_packet_length; i++)
      {
        uint16_t pixel_row = frame_lidar.frame_data.packet_data[packet_index].point_data[i].pixel_row;
        uint16_t pixel_column = frame_lidar.frame_data.packet_data[packet_index].point_data[i].pixel_column;
        if(((pixel_row < downsampling_row_th) || (pixel_row > downsampling_from_top_row_th)) && ((pixel_row % downsampling_row_factor != 0) || (pixel_column % downsampling_col_factor != 0)))
        {
          continue;
        }
        if((pixel_column > pixel_col_upper) || (pixel_column < pixel_col_lower))
        {
          continue;
        }

        double tof = frame_lidar.frame_data.packet_data[packet_index].point_data[i].radius;
        pixel_row = pixel_row + pixel_row_offset;
        pixel_column = pixel_column + pixel_col_offset;
        double Range = tof / tof_factor * sof;
        double x = Range * calibration_x[calibration_index][pixel_row][pixel_column];
        double y = Range * calibration_y[calibration_index][pixel_row][pixel_column];
        double z = -Range * calibration_z[calibration_index][pixel_row][pixel_column];
        if (Range <= min_x)
        {
          continue;
        }
        if (tf_mode == true)
        {
          data->points[point_num].x = x * lidar2car_array[0] + y * lidar2car_array[1] + z * lidar2car_array[2] + lidar2car_array[3];
          data->points[point_num].y = x * lidar2car_array[4] + y * lidar2car_array[5] + z * lidar2car_array[6] + lidar2car_array[7];
          data->points[point_num].z = x * lidar2car_array[8] + y * lidar2car_array[9] + z * lidar2car_array[10] + lidar2car_array[11];
        }
        else
        {
          data->points[point_num].x = x;
          data->points[point_num].y = y;
          data->points[point_num].z = z;
        }
        data->points[point_num].reflectivity = frame_lidar.frame_data.packet_data[packet_index].point_data[i].reflectivity;
        data->points[point_num].timestamp_us = ts_time_us; // us
        point_num++;
      }
    }
    data->point_num = point_num;
    data->frame_num = frame_lidar.frame_data.frame_num;
    if(point_num > 0)
    {
      data->timestamp_us = data->points[0].timestamp_us;
    }
    else
    {
      data->timestamp_us = (uint64_t)frame_lidar.frame_data.packet_data[0].time_stamp1 * 1000 * 1000 + (uint64_t)frame_lidar.frame_data.packet_data[0].time_stamp2 / 1000;
    }
  }
    

}


void HascoLidar::init_pointcloud2_header(sensor_msgs::msg::PointCloud2 &cloud) {
  cloud.header.frame_id.assign("hasco_lidar");
  cloud.height = 1;
  cloud.width = 0;
  cloud.fields.resize(5);
  cloud.fields[0].offset = 0;
  cloud.fields[0].name = "x";
  cloud.fields[0].count = 1;
  cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
  cloud.fields[1].offset = 4;
  cloud.fields[1].name = "y";
  cloud.fields[1].count = 1;
  cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
  cloud.fields[2].offset = 8;
  cloud.fields[2].name = "z";
  cloud.fields[2].count = 1;
  cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
  cloud.fields[3].offset = 12;
  cloud.fields[3].name = "intensity";
  cloud.fields[3].count = 1;
  cloud.fields[3].datatype = sensor_msgs::msg::PointField::UINT8;
  cloud.fields[4].offset = offsetof(Point2, timestamp_us); // Match the padded struct copied into cloud.data.
  cloud.fields[4].name = "timestamp";
  cloud.fields[4].count = 1;
  cloud.fields[4].datatype = sensor_msgs::msg::PointField::UINT32;
  cloud.point_step = sizeof(Point2);
}

void HascoLidar::init_pointcloud2int16_header(sensor_msgs::msg::PointCloud2 &cloud) {
  cloud.header.frame_id.assign("hasco_lidar");
  cloud.height = 1;
  cloud.width = 0;
  cloud.fields.resize(5);
  cloud.fields[0].offset = 0;
  cloud.fields[0].name = "x";
  cloud.fields[0].count = 1;
  cloud.fields[0].datatype = sensor_msgs::msg::PointField::INT16;
  cloud.fields[1].offset = 2;
  cloud.fields[1].name = "y";
  cloud.fields[1].count = 1;
  cloud.fields[1].datatype = sensor_msgs::msg::PointField::INT16;
  cloud.fields[2].offset = 4;
  cloud.fields[2].name = "z";
  cloud.fields[2].count = 1;
  cloud.fields[2].datatype = sensor_msgs::msg::PointField::INT16;
  cloud.fields[3].offset = 6;
  cloud.fields[3].name = "intensity";
  cloud.fields[3].count = 1;
  cloud.fields[3].datatype = sensor_msgs::msg::PointField::UINT8;
  cloud.fields[4].offset = 7;
  cloud.fields[4].name = "index";
  cloud.fields[4].count = 1;
  cloud.fields[4].datatype = sensor_msgs::msg::PointField::UINT8;
  cloud.point_step = sizeof(Point2Int16);
}

void HascoLidar::publish_pointcloud2(MergedPointCloud &data,sensor_msgs::msg::PointCloud2 &cloud) {
  HascoLidar hasco_lidar;
  hasco_lidar.init_pointcloud2_header(cloud);
  cloud.point_step = sizeof(Point2);
  for(uint8_t i = 0;i < data.pointcloud.size();i++)
  {
    cloud.width = cloud.width + data.pointcloud[i].point_num;
  }
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense     = true;
  cloud.header.stamp = rclcpp::Time(data.timestamp_us / 1000000, (data.timestamp_us % 1000000) * 1000);

  std::vector<Point2> points;
  for(uint8_t lidar_num = 0;lidar_num < data.pointcloud.size();lidar_num++)
  {
    for (uint32_t i = 0; i < data.pointcloud[lidar_num].point_num; i++) 
    {
      Point2 point;
      point.x = data.pointcloud[lidar_num].points[i].x;
      point.y = data.pointcloud[lidar_num].points[i].y;
      point.z = data.pointcloud[lidar_num].points[i].z;
      point.intensity = data.pointcloud[lidar_num].points[i].reflectivity;
      point.timestamp_us = data.pointcloud[lidar_num].points[i].timestamp_us - data.timestamp_us;
      points.push_back(std::move(point));
    }
  }
  cloud.data.resize(cloud.width * sizeof(Point2));
  memcpy(cloud.data.data(), points.data(), cloud.width * sizeof(Point2));
}

void HascoLidar::publish_pointcloud2int16(MergedPointCloud &data,sensor_msgs::msg::PointCloud2 &cloud) {
  HascoLidar hasco_lidar;
  hasco_lidar.init_pointcloud2int16_header(cloud);
  cloud.point_step = sizeof(Point2Int16);
  for(uint8_t i = 0;i < data.pointcloud.size();i++)
  {
    cloud.width = cloud.width + data.pointcloud[i].point_num;
  }
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense     = true;
  cloud.header.stamp = rclcpp::Time(data.timestamp_us / 1000000, (data.timestamp_us % 1000000) * 1000);

  std::vector<Point2Int16> points;
  for(uint8_t lidar_num = 0;lidar_num < data.pointcloud.size();lidar_num++)
  {
    for (uint32_t i = 0; i < data.pointcloud[lidar_num].point_num; i++) 
    {
      Point2Int16 point;
      point.x = data.pointcloud[lidar_num].points[i].x * 100;//cm
      point.y = data.pointcloud[lidar_num].points[i].y * 100;//cm
      point.z = data.pointcloud[lidar_num].points[i].z * 100;//cm
      point.intensity = data.pointcloud[lidar_num].points[i].reflectivity;
      point.index = data.pointcloud[lidar_num].index;
      points.push_back(std::move(point));
    }
  }
  cloud.data.resize(cloud.width * sizeof(Point2Int16));
  memcpy(cloud.data.data(), points.data(), cloud.width * sizeof(Point2Int16));
}

std::vector<std::string> HascoLidar::splitString(const std::string& str, char delimiter) {
  std::vector<std::string> tokens;
  std::stringstream ss(str);
  std::string token;
  
  while (std::getline(ss, token, delimiter)) {
      tokens.push_back(token);
  }
  
  return tokens;
}

uint8_t HascoLidar::diagnostics_service(uint8_t packet_data[], diagnostic_msgs::msg::DiagnosticStatus *status) {

  uint8_t fault_level = 0;

  // uint16_t critical_fault = ((uint16_t)packet_data[safety_status_index] << 8) + (uint16_t)packet_data[safety_status_index + 1];
  // uint16_t critical_fault = 0;
  // uint16_t major_fault = ((uint16_t)packet_data[safety_status_index + 2] << 8) + (uint16_t)packet_data[safety_status_index + 3];
  // uint16_t major_fault = 0;
  // uint16_t minor_fault = ((uint16_t)packet_data[safety_status_index + 4] << 8) + (uint16_t)packet_data[safety_status_index + 5];
  // uint32_t minor_fault = ((uint32_t)packet_data[7] << 24) + ((uint32_t)packet_data[6] << 16) + ((uint32_t)packet_data[5] << 8) + (uint32_t)packet_data[4];

  // if(minor_fault > 0)
  // {
  //   status->level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  //   status->message = "minor level";
  //   fault_level = 1;
  //   for(uint8_t i = 0;i < 32;i++)
  //   {
  //     diagnostic_msgs::msg::KeyValue kv;
  //     kv.key = minor_fault_list[i];
  //     kv.value = std::to_string((minor_fault >> i) & 0x01);
  //     if(kv.value == "1")
  //     {
  //       status->values.push_back(kv);
  //     }
  //   }
  // }

  // if(major_fault > 0)
  // {
  //   status->level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  //   status->message = "major level";
  //   fault_level = 2;
  //   for(uint8_t i = 0;i < 16;i++)
  //   {
  //     diagnostic_msgs::msg::KeyValue kv;
  //     kv.key = major_fault_list[i];
  //     kv.value = std::to_string((major_fault >> i) & 0x01);
  //     if(kv.value == "1")
  //     {
  //       status->values.push_back(kv);
  //     }
  //   }
  // }

  // if(critical_fault > 0)
  // {
  //   status->level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  //   status->message = "critical level";
  //   fault_level = 3;
  //   for(uint8_t i = 0;i < 16;i++)
  //   {
  //     diagnostic_msgs::msg::KeyValue kv;
  //     kv.key = critical_fault_list[i];
  //     kv.value = std::to_string((critical_fault >> i) & 0x01);
  //     if(kv.value == "1")
  //     {
  //       status->values.push_back(kv);
  //     }
  //   }
  // }

  status->level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  status->message = "no faluts";
  uint32_t fault_info = ((uint32_t)packet_data[7] << 24) + ((uint32_t)packet_data[6] << 16) + ((uint32_t)packet_data[5] << 8) + (uint32_t)packet_data[4];

  if(fault_info > 0)
  {
    for(uint8_t i = 0;i < 32;i++)
    {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = minor_fault_list[i];
      kv.value = std::to_string((fault_info >> i) & 0x01);
      std::vector<std::string> result = splitString(minor_fault_list[i], '|');
      if((kv.value == "1") && (result[0] == "1"))
      {
        if(status->level != diagnostic_msgs::msg::DiagnosticStatus::ERROR)
        {
          status->level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
          status->message = "warn level";
        }
        fault_level = 1;
        status->values.push_back(kv);
        if(result[1] == "ERROR")
        {
          status->level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
          status->message = "error level";
        }
      }
    }
  }


  return fault_level;

}

void HascoLidar::set_diagnostics(std::string message, std::string level, std::string name, uint16_t port, std::string key, std::string value, diagnostic_msgs::msg::DiagnosticStatus *status)
{
  if(level == "WARN")
  {
    if(status->level != diagnostic_msgs::msg::DiagnosticStatus::ERROR)
    {
      status->level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    }
  } else if(level == "ERROR") {
    status->level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  } else if(level == "STALE") {
    status->level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
  } else {
    status->level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  }
  
  status->message = message;
  status->name = name;
  std::string hardware_id;
  if(port == 9191)
  {
    hardware_id = "192.168.225.106";
  } else if(port == 9192) {
    hardware_id = "192.168.225.107";
  } else if(port == 9193) {
    hardware_id = "192.168.225.108";
  } else if(port == 9194) {
    hardware_id = "192.168.225.109";
  } else if(port == 9195) {
    hardware_id = "192.168.225.110";
  } else if(port == 8081) {
    hardware_id = "null";
  } else {
    hardware_id = "172.23.37.200";
  }

  status->hardware_id = hardware_id;
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  status->values.push_back(kv);

}

void HascoLidar::clear_diagnostics(std::string name, uint16_t port, diagnostic_msgs::msg::DiagnosticStatus *status)
{
  status->level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  status->message = "no faluts";
  std::string hardware_id;
  if(port == 9191)
  {
    hardware_id = "192.168.225.106";
  } else if(port == 9192) {
    hardware_id = "192.168.225.107";
  } else if(port == 9193) {
    hardware_id = "192.168.225.108";
  } else if(port == 9194) {
    hardware_id = "192.168.225.109";
  } else if(port == 9195) {
    hardware_id = "192.168.225.110";
  } else if(port == 8081) {
    hardware_id = "null";
  } else {
    hardware_id = "172.23.37.200";
  }

  status->hardware_id = hardware_id;
  status->name = name;
  status->values.clear();
}
