#include <iostream>
#include <fstream>
#include <string>
#include <chrono>
#include <thread>
#include "src/lidar_service.hpp"
#include <unistd.h>
#include <limits.h> 
#include "json/nlohmann/json.hpp"
#include <semaphore.h>
#include <mutex>
#include <atomic>
#include <csignal>

std::mutex mtx;
std::atomic<bool> shutdown_requested(false);
static constexpr size_t kLidarCount = 4;
bool lidar_receive_enable[kLidarCount] = {true, true, true, true};
bool lidar_publish_enable[kLidarCount] = {true, true, true, true};

//lidar1
HascoLidar::RawData frame_lidar1 = {0};
HascoLidar::RawData frame_lidar_in1 = {0};
bool parse_flag1 = false;
HascoLidar::RawFrameInfo frame_info_buf1 = {0};
uint16_t packets_cnt1 = 0;
bool create_frame_completed1 = false;
bool parse_completed1 = false;
HascoLidar::PointCloud pub_data1 = {0};
//lidar2
HascoLidar::RawData frame_lidar2 = {0};
HascoLidar::RawData frame_lidar_in2 = {0};
bool parse_flag2 = false;
HascoLidar::RawFrameInfo frame_info_buf2 = {0};
uint16_t packets_cnt2 = 0;
bool create_frame_completed2 = false;
bool parse_completed2 = false;
HascoLidar::PointCloud pub_data2 = {0};
//lidar3
HascoLidar::RawData frame_lidar3 = {0};
HascoLidar::RawData frame_lidar_in3 = {0};
bool parse_flag3 = false;
HascoLidar::RawFrameInfo frame_info_buf3 = {0};
uint16_t packets_cnt3 = 0;
bool create_frame_completed3 = false;
bool parse_completed3 = false;
HascoLidar::PointCloud pub_data3 = {0};
//lidar4
HascoLidar::RawData frame_lidar4 = {0};
HascoLidar::RawData frame_lidar_in4 = {0};
bool parse_flag4 = false;
HascoLidar::RawFrameInfo frame_info_buf4 = {0};
uint16_t packets_cnt4 = 0;
bool create_frame_completed4 = false;
bool parse_completed4 = false;
HascoLidar::PointCloud pub_data4 = {0};

diagnostic_msgs::msg::DiagnosticArray diag_array;
diagnostic_msgs::msg::DiagnosticStatus status1;
diagnostic_msgs::msg::DiagnosticStatus status2;
diagnostic_msgs::msg::DiagnosticStatus status3;
diagnostic_msgs::msg::DiagnosticStatus status4;

sem_t semaphore1;
sem_t semaphore2;
sem_t semaphore3;
sem_t semaphore4;
sem_t semaphore_merged;

// 用于存储socket文件描述符，以便退出时关闭
std::atomic<int16_t> socket_fd1(-1);
std::atomic<int16_t> socket_fd2(-1);
std::atomic<int16_t> socket_fd3(-1);
std::atomic<int16_t> socket_fd4(-1);
std::atomic<int16_t> socket_fd_diag(-1);


bool return_flag = false;

auto &hasco_lidar_ = HascoLidar::getInstance();



void HascoLidar::parse_thread1(void)
{
  while (rclcpp::ok())
  {
    sem_wait(&semaphore1);
    if (parse_flag1 == true)
    { 
      parse_flag1 = false;
      parse_data(frame_lidar_in1, hasco_lidar_.pos1lidar2car_transformMatrix, hasco_lidar_.pixel_row_offset[0],hasco_lidar_.pixel_col_offset[0], 
      hasco_lidar_.downsampling_row_th[0], hasco_lidar_.downsampling_row_factor[0], hasco_lidar_.downsampling_col_factor[0], hasco_lidar_.pixel_col_upper, hasco_lidar_.pixel_col_lower,hasco_lidar_.downsampling_from_top_row_th[0], &pub_data1);//
      pub_data1.index = 1;
      if(pub_data1.point_num == 0)
      {
        RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1033 lidar1-no vaild points");
      }
      parse_completed1 = true;
      sem_post(&semaphore_merged);
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void HascoLidar::parse_thread2(void)
{
  while (rclcpp::ok())
  {
    sem_wait(&semaphore2);
    if (parse_flag2 == true)
    { 
      parse_flag2 = false;
      parse_data(frame_lidar_in2, hasco_lidar_.pos2lidar2car_transformMatrix, hasco_lidar_.pixel_row_offset[1],hasco_lidar_.pixel_col_offset[1], 
      hasco_lidar_.downsampling_row_th[1], hasco_lidar_.downsampling_row_factor[1], hasco_lidar_.downsampling_col_factor[1], hasco_lidar_.pixel_col_upper, hasco_lidar_.pixel_col_lower,hasco_lidar_.downsampling_from_top_row_th[1], &pub_data2);//
      pub_data2.index = 2;
      if(pub_data2.point_num == 0)
      {
        RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1034 lidar2-no vaild points");
      }
      parse_completed2 = true;
      sem_post(&semaphore_merged);
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void HascoLidar::parse_thread3(void)
{
  while (rclcpp::ok())
  {
    sem_wait(&semaphore3);
    if (parse_flag3 == true)
    { 
      parse_flag3 = false;
      parse_data(frame_lidar_in3, hasco_lidar_.pos3lidar2car_transformMatrix, hasco_lidar_.pixel_row_offset[2],hasco_lidar_.pixel_col_offset[2], 
      hasco_lidar_.downsampling_row_th[2], hasco_lidar_.downsampling_row_factor[2], hasco_lidar_.downsampling_col_factor[2], hasco_lidar_.pixel_col_upper, hasco_lidar_.pixel_col_lower,hasco_lidar_.downsampling_from_top_row_th[2], &pub_data3);//
      pub_data3.index = 3;
      if(pub_data3.point_num == 0)
      {
        RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1035 lidar3-no vaild points");
      }
      parse_completed3 = true;
      sem_post(&semaphore_merged);
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void HascoLidar::parse_thread4(void)
{
  while (rclcpp::ok())
  {
    sem_wait(&semaphore4);
    if (parse_flag4 == true)
    { 
      parse_flag4 = false;
      parse_data(frame_lidar_in4, hasco_lidar_.pos4lidar2car_transformMatrix, hasco_lidar_.pixel_row_offset[3],hasco_lidar_.pixel_col_offset[3], 
      hasco_lidar_.downsampling_row_th[3], hasco_lidar_.downsampling_row_factor[3], hasco_lidar_.downsampling_col_factor[3], hasco_lidar_.pixel_col_upper, hasco_lidar_.pixel_col_lower,hasco_lidar_.downsampling_from_top_row_th[3], &pub_data4);//
      pub_data4.index = 4;
      if(pub_data4.point_num == 0)
      {
        RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1036 lidar4-no vaild points");
      }
      parse_completed4 = true;
      sem_post(&semaphore_merged);
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void HascoLidar::packets_thread1(void) 
{
  int16_t sockfd = hasco_lidar_.create_socket(hasco_lidar_.port1);
  socket_fd1.store(sockfd);  // 保存socket文件描述符
  if(sockfd < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1006 create socket1 error");
    hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port1, "Critical - Fail to create socket1", "1", &status1);
    // diag_array.status.push_back(status1);
    // hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port1, &status1);
    return_flag = true;
  }
  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: socket1 done");
  while (rclcpp::ok())
  {
    memset(&frame_lidar1, 0, sizeof(HascoLidar::RawData));
    rclcpp::Time now = clock->now();
    int64_t socket_timeout = now.nanoseconds();
    int64_t socket_len_error = now.nanoseconds();
    while (rclcpp::ok())
    {
      int16_t ret = 0;
      uint8_t packet_data[890] = {0};
      ret = recv(sockfd, packet_data, ret_num + INDEX_OFFSET, 0);
      if (ret == ret_num)
      {
        now = clock->now();
        socket_timeout = now.nanoseconds();
        socket_len_error = now.nanoseconds();
        HascoLidar::RawPacketInfo packet_info = {0};
        get_raw_data(packet_data, &packet_info);//
        memcpy(&frame_info_buf1.packet_data[packets_cnt1], &packet_info, sizeof(HascoLidar::RawPacketInfo));
        packets_cnt1++;
        if (packet_info.sub_frame_num == (hasco_lidar_.packets_num - 1))
        {
          if (packets_cnt1 != hasco_lidar_.packets_num)
          {
            RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1007 packets1 error: %d", (uint16_t)packets_cnt1);
            hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port1, "Minor - Packets1 number is incorrect", "1", &status1);
          }
          else
          {
            create_frame_completed1 = true;
            frame_info_buf1.frame_num = packet_info.frame_num;
            memcpy(&frame_lidar1.frame_data, &frame_info_buf1, sizeof(HascoLidar::RawFrameInfo));
          }
          memset(&frame_info_buf1, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt1 = 0;
        }
        if(packets_cnt1 >= hasco_lidar_.packets_num)
        {
          memset(&frame_info_buf1, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt1 = 0;
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1008 packets1 lost");
          hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port1, "Minor - Packets1 lost", "1", &status1);
        }
      }
      else if (ret > 0)
      {
        now = clock->now();
        if((now.nanoseconds() - socket_len_error) > FAULT_PERIOD_TH) {
          RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1009 packets1 length is error. ret: %d", ret);
          hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port1, "Critical - Packets1 length is incorrect", "1", &status1);
          socket_len_error = now.nanoseconds();
        }
        socket_timeout = now.nanoseconds();
      }
      else
      {
        now = clock->now();
        if((now.nanoseconds() - socket_timeout) > FAULT_PERIOD_TH) {
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1010 socket1 timeout");
          hasco_lidar_.set_diagnostics("major level", "WARN", "lidar service diagnostics info", hasco_lidar_.port1, "Major - Socket1 timeout", "1", &status1);
          socket_timeout = now.nanoseconds();
        }
        socket_len_error = now.nanoseconds();
      }
      if (create_frame_completed1 == true)
      {
        create_frame_completed1 = false;
        memcpy(&frame_lidar_in1, &frame_lidar1, sizeof(HascoLidar::RawData));
        parse_flag1 = true;
        sem_post(&semaphore1);
        break;
      }
    }
  }
}

void HascoLidar::packets_thread2(void) 
{
  int16_t sockfd = hasco_lidar_.create_socket(hasco_lidar_.port2);
  socket_fd2.store(sockfd);  // 保存socket文件描述符
  if(sockfd < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1011 create socket2 error");
    hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port2, "Critical - Fail to create socket2", "1", &status2);
    // diag_array.status.push_back(status2);
    // hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port2, &status2);
    return_flag = true;
  }
  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: socket2 done");
  while (rclcpp::ok())
  {
    memset(&frame_lidar2, 0, sizeof(HascoLidar::RawData));
    rclcpp::Time now = clock->now();
    int64_t socket_timeout = now.nanoseconds();
    int64_t socket_len_error = now.nanoseconds();
    while (rclcpp::ok())
    {
      int16_t ret = 0;
      uint8_t packet_data[890] = {0};
      ret = recv(sockfd, packet_data, ret_num + INDEX_OFFSET, 0);
      if (ret == ret_num)
      {
        now = clock->now();
        socket_timeout = now.nanoseconds();
        socket_len_error = now.nanoseconds();
        HascoLidar::RawPacketInfo packet_info = {0};
        get_raw_data(packet_data, &packet_info);//
        memcpy(&frame_info_buf2.packet_data[packets_cnt2], &packet_info, sizeof(HascoLidar::RawPacketInfo));
        packets_cnt2++;
        if (packet_info.sub_frame_num == (hasco_lidar_.packets_num - 1))
        {
          if (packets_cnt2 != hasco_lidar_.packets_num)
          {
            RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1012 packets2 error: %d", (uint16_t)packets_cnt2);
            hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port2, "Minor - Packets2 number is incorrect", "1", &status2);
          }
          else
          {
            create_frame_completed2 = true;
            frame_info_buf2.frame_num = packet_info.frame_num;
            memcpy(&frame_lidar2.frame_data, &frame_info_buf2, sizeof(HascoLidar::RawFrameInfo));
          }
          memset(&frame_info_buf2, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt2 = 0;
        }
        if(packets_cnt2 >= hasco_lidar_.packets_num)
        {
          memset(&frame_info_buf2, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt2 = 0;
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1013 packets2 lost");
          hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port2, "Minor - Packets2 lost", "1", &status2);
        }
      }
      else if (ret > 0)
      {
        now = clock->now();
        if((now.nanoseconds() - socket_len_error) > FAULT_PERIOD_TH) {
          RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1014 packets2 length is error. ret: %d", ret);
          hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port2, "Critical - Packets2 length is incorrect", "1", &status2);
          socket_len_error = now.nanoseconds();
        }
        socket_timeout = now.nanoseconds();
      }
      else
      {
        now = clock->now();
        if((now.nanoseconds() - socket_timeout) > FAULT_PERIOD_TH) {
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1015 socket2 timeout");
          hasco_lidar_.set_diagnostics("major level", "WARN", "lidar service diagnostics info", hasco_lidar_.port2, "Major - Socket2 timeout", "1", &status2);
          socket_timeout = now.nanoseconds();
        }
        socket_len_error = now.nanoseconds();
      }
      if (create_frame_completed2 == true)
      {
        create_frame_completed2 = false;
        memcpy(&frame_lidar_in2, &frame_lidar2, sizeof(HascoLidar::RawData));
        parse_flag2 = true;
        sem_post(&semaphore2);
        break;
      }
    }
  }
}

void HascoLidar::packets_thread3(void) 
{
  int16_t sockfd = hasco_lidar_.create_socket(hasco_lidar_.port3);
  socket_fd3.store(sockfd);  // 保存socket文件描述符
  if(sockfd < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1016 create socket3 error");
    hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port3, "Critical - Fail to create socket3", "1", &status3);
    // diag_array.status.push_back(status3);
    // hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port3, &status3);
    return_flag = true;
  }
  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: socket3 done");
  while (rclcpp::ok())
  {
    memset(&frame_lidar3, 0, sizeof(HascoLidar::RawData));
    rclcpp::Time now = clock->now();
    int64_t socket_timeout = now.nanoseconds();
    int64_t socket_len_error = now.nanoseconds();
    while (rclcpp::ok())
    {
      int16_t ret = 0;
      uint8_t packet_data[890] = {0};
      ret = recv(sockfd, packet_data, ret_num + INDEX_OFFSET, 0);
      if (ret == ret_num)
      {
        now = clock->now();
        socket_timeout = now.nanoseconds();
        socket_len_error = now.nanoseconds();
        HascoLidar::RawPacketInfo packet_info = {0};
        get_raw_data(packet_data, &packet_info);//
        memcpy(&frame_info_buf3.packet_data[packets_cnt3], &packet_info, sizeof(HascoLidar::RawPacketInfo));
        packets_cnt3++;
        if (packet_info.sub_frame_num == (hasco_lidar_.packets_num - 1))
        {
          if (packets_cnt3 != hasco_lidar_.packets_num)
          {
            RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1017 packets3 error: %d", (uint16_t)packets_cnt3);
            hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port3, "Minor - Packets3 number is incorrect", "1", &status3);
          }
          else
          {
            create_frame_completed3 = true;
            frame_info_buf3.frame_num = packet_info.frame_num;
            memcpy(&frame_lidar3.frame_data, &frame_info_buf3, sizeof(HascoLidar::RawFrameInfo));
          }
          memset(&frame_info_buf3, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt3 = 0;
        }
        if(packets_cnt3 >= hasco_lidar_.packets_num)
        {
          memset(&frame_info_buf3, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt3 = 0;
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1018 packets3 lost");
          hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port3, "Minor - Packets3 lost", "1", &status3);
        }
      }
      else if (ret > 0)
      {
        now = clock->now();
        if((now.nanoseconds() - socket_len_error) > FAULT_PERIOD_TH) {
          RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1019 packets3 length is error. ret: %d", ret);
          hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port3, "Critical - Packets3 length is incorrect", "1", &status3);
          socket_len_error = now.nanoseconds();
        }
        socket_timeout = now.nanoseconds();
      }
      else
      {
        now = clock->now();
        if((now.nanoseconds() - socket_timeout) > FAULT_PERIOD_TH) {
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1020 socket3 timeout");
          hasco_lidar_.set_diagnostics("major level", "WARN", "lidar service diagnostics info", hasco_lidar_.port3, "Major - Socket3 timeout", "1", &status3);
          socket_timeout = now.nanoseconds();
        }
        socket_len_error = now.nanoseconds();
      }
      if (create_frame_completed3 == true)
      {
        create_frame_completed3 = false;
        memcpy(&frame_lidar_in3, &frame_lidar3, sizeof(HascoLidar::RawData));
        parse_flag3 = true;
        sem_post(&semaphore3);
        break;
      }
    }
  }
}

void HascoLidar::packets_thread4(void) 
{
  int16_t sockfd = hasco_lidar_.create_socket(hasco_lidar_.port4);
  socket_fd4.store(sockfd);  // 保存socket文件描述符
  if(sockfd < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1021 create socket4 error");
    hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port4, "Critical - Fail to create socket4", "1", &status4);
    // diag_array.status.push_back(status4);
    // hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port4, &status4);
    return_flag = true;
  }
  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: socket4 done");
  while (rclcpp::ok())
  {
    memset(&frame_lidar4, 0, sizeof(HascoLidar::RawData));
    rclcpp::Time now = clock->now();
    int64_t socket_timeout = now.nanoseconds();
    int64_t socket_len_error = now.nanoseconds();
    while (rclcpp::ok())
    {
      int16_t ret = 0;
      uint8_t packet_data[890] = {0};
      ret = recv(sockfd, packet_data, ret_num + INDEX_OFFSET, 0);
      if (ret == ret_num)
      {
        now = clock->now();
        socket_timeout = now.nanoseconds();
        socket_len_error = now.nanoseconds();
        HascoLidar::RawPacketInfo packet_info = {0};
        get_raw_data(packet_data, &packet_info);//
        memcpy(&frame_info_buf4.packet_data[packets_cnt4], &packet_info, sizeof(HascoLidar::RawPacketInfo));
        packets_cnt4++;
        if (packet_info.sub_frame_num == (hasco_lidar_.packets_num - 1))
        {
          if (packets_cnt4 != hasco_lidar_.packets_num)
          {
            RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1022 packets4 error: %d", (uint16_t)packets_cnt4);
            hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port4, "Minor - Packets4 number is incorrect", "1", &status4);
          }
          else
          {
            create_frame_completed4 = true;
            frame_info_buf4.frame_num = packet_info.frame_num;
            memcpy(&frame_lidar4.frame_data, &frame_info_buf4, sizeof(HascoLidar::RawFrameInfo));
          }
          memset(&frame_info_buf4, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt4 = 0;
        }
        if(packets_cnt4 >= hasco_lidar_.packets_num)
        {
          memset(&frame_info_buf4, 0, sizeof(HascoLidar::RawFrameInfo));
          packets_cnt4 = 0;
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1023 packets4 lost");
          hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", hasco_lidar_.port4, "Minor - Packets4 lost", "1", &status4);
        }
      }
      else if (ret > 0)
      {
        now = clock->now();
        if((now.nanoseconds() - socket_len_error) > FAULT_PERIOD_TH) {
          RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1024 packets4 length is error. ret: %d", ret);
          hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.port4, "Critical - Packets4 length is incorrect", "1", &status4);
          socket_len_error = now.nanoseconds();
        }
        socket_timeout = now.nanoseconds();
      }
      else
      {
        now = clock->now();
        if((now.nanoseconds() - socket_timeout) > FAULT_PERIOD_TH) {
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1025 socket4 timeout");
          hasco_lidar_.set_diagnostics("major level", "WARN", "lidar service diagnostics info", hasco_lidar_.port4, "Major - Socket4 timeout", "1", &status4);
          socket_timeout = now.nanoseconds();
        }
        socket_len_error = now.nanoseconds();
      }
      if (create_frame_completed4 == true)
      {
        create_frame_completed4 = false;
        memcpy(&frame_lidar_in4, &frame_lidar4, sizeof(HascoLidar::RawData));
        parse_flag4 = true;
        sem_post(&semaphore4);
        break;
      }
    }
  }
}

void HascoLidar::merged_thread(void)
{
  rclcpp::Time now = hasco_lidar_.clock->now();
  int64_t sync_warning_time = now.nanoseconds();
  uint32_t ptp_timeout = 0;
  auto all_enabled_channels_ready = [&]() -> bool
  {
    return (!lidar_receive_enable[0] || parse_completed1) &&
           (!lidar_receive_enable[1] || parse_completed2) &&
           (!lidar_receive_enable[2] || parse_completed3) &&
           (!lidar_receive_enable[3] || parse_completed4);
  };
  auto reset_enabled_parse_flags = [&]()
  {
    if (lidar_receive_enable[0]) parse_completed1 = false;
    if (lidar_receive_enable[1]) parse_completed2 = false;
    if (lidar_receive_enable[2]) parse_completed3 = false;
    if (lidar_receive_enable[3]) parse_completed4 = false;
  };
  auto append_pointcloud = [&](HascoLidar::MergedPointCloud &dst, uint8_t index)
  {
    switch (index)
    {
      case 0:
        if (lidar_publish_enable[0] && pub_data1.point_num > 0)
        {
          dst.pointcloud.push_back(pub_data1);
        }
        break;
      case 1:
        if (lidar_publish_enable[1] && pub_data2.point_num > 0)
        {
          dst.pointcloud.push_back(pub_data2);
        }
        break;
      case 2:
        if (lidar_publish_enable[2] && pub_data3.point_num > 0)
        {
          dst.pointcloud.push_back(pub_data3);
        }
        break;
      case 3:
        if (lidar_publish_enable[3] && pub_data4.point_num > 0)
        {
          dst.pointcloud.push_back(pub_data4);
        }
        break;
      default:
        break;
    }
  };
  auto publish_time_topic = [&](uint64_t timestamp_us)
  {
    builtin_interfaces::msg::Time pointscloud_time;
    pointscloud_time.sec = timestamp_us / 1000000;
    pointscloud_time.nanosec = (timestamp_us % 1000000) * 1000;
    hasco_lidar_.pointscloud_time->publish(pointscloud_time);
  };
  auto active_channel_count = [&]() -> uint8_t
  {
    return static_cast<uint8_t>(lidar_receive_enable[0]) +
           static_cast<uint8_t>(lidar_receive_enable[1]) +
           static_cast<uint8_t>(lidar_receive_enable[2]) +
           static_cast<uint8_t>(lidar_receive_enable[3]);
  };
  while (rclcpp::ok())
  {
    sem_wait(&semaphore_merged);
    if (!all_enabled_channels_ready())
    {
      continue;
    }

    if (active_channel_count() == 0)
    {
      continue;
    }

    reset_enabled_parse_flags();
    now = hasco_lidar_.clock->now();

    if (hasco_lidar_.if_multi == true)
    {
      std::vector<uint64_t> time;
      if (lidar_receive_enable[0] && pub_data1.point_num > 0) time.push_back(pub_data1.timestamp_us);
      if (lidar_receive_enable[1] && pub_data2.point_num > 0) time.push_back(pub_data2.timestamp_us);
      if (lidar_receive_enable[2] && pub_data3.point_num > 0) time.push_back(pub_data3.timestamp_us);
      if (lidar_receive_enable[3] && pub_data4.point_num > 0) time.push_back(pub_data4.timestamp_us);

      if(time.size() >= 2)
      {
        uint64_t min_val = time[0];
        uint64_t max_val = time[0];
        for (size_t i = 1; i < time.size(); ++i)
        {
          if (time[i] < min_val) min_val = time[i];
          if (time[i] > max_val) max_val = time[i];
        }
        if (abs(static_cast<int64_t>(max_val) - static_cast<int64_t>(min_val)) > 150000)
        {
          if((now.nanoseconds() - sync_warning_time) > FAULT_PERIOD_TH) {
            diagnostic_msgs::msg::DiagnosticStatus status;
            hasco_lidar_.set_diagnostics("major level", "WARN", "lidar service diagnostics info", config_port, "Major - Sync warning", "1", &status);
            std::unique_lock<std::mutex> lock(mtx);
            diag_array.status.push_back(status);
            lock.unlock();
            sync_warning_time = now.nanoseconds();
          }
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1026 sync warning");
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar1 timestamp_us: %ld", pub_data1.timestamp_us);
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar2 timestamp_us: %ld", pub_data2.timestamp_us);
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar3 timestamp_us: %ld", pub_data3.timestamp_us);
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar4 timestamp_us: %ld", pub_data4.timestamp_us);
        } else {
          sync_warning_time = now.nanoseconds();
        }
      }

      HascoLidar::MergedPointCloud pub_data_merged;
      append_pointcloud(pub_data_merged, 0);
      append_pointcloud(pub_data_merged, 1);
      append_pointcloud(pub_data_merged, 2);
      append_pointcloud(pub_data_merged, 3);

      if (pub_data_merged.pointcloud.empty())
      {
        bool any_publish_enabled = lidar_publish_enable[0] || lidar_publish_enable[1] || lidar_publish_enable[2] || lidar_publish_enable[3];
        if (any_publish_enabled)
        {
          diagnostic_msgs::msg::DiagnosticStatus status;
          hasco_lidar_.set_diagnostics("minor level", "WARN", "lidar service diagnostics info", config_port, "Minor - no vaild points", "1", &status);
          std::unique_lock<std::mutex> lock(mtx);
          diag_array.status.push_back(status);
          lock.unlock();
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1032 no vaild points");
        }
        continue;
      }

      uint64_t min_val = 0;
      bool has_time = false;
      for (const auto &pc : pub_data_merged.pointcloud)
      {
        if (pc.point_num == 0)
        {
          continue;
        }
        if ((!has_time) || (pc.timestamp_us < min_val))
        {
          min_val = pc.timestamp_us;
          has_time = true;
        }
      }
      pub_data_merged.timestamp_us = has_time ? min_val : pub_data_merged.pointcloud.front().timestamp_us;

      sensor_msgs::msg::PointCloud2 cloud;
      if (hasco_lidar_.precision_mode == 1)
      {
        publish_pointcloud2int16(pub_data_merged, cloud);//
      }
      else
      {
        publish_pointcloud2(pub_data_merged, cloud);//
      }
      hasco_lidar_.pointscloud_publisher_merged->publish(cloud);
      //RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: merged potins num: %d", cloud.width);
    
      if (fabs(cloud.header.stamp.sec - now.seconds()) > 100)
      {
        ptp_timeout++;
        if (ptp_timeout > 100)
        {
          RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1027 ptp timeout");
          //RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: system time: %f", now.seconds());
          //RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: lidar time: %f", cloud.header.stamp.sec);
          ptp_timeout = 0;
        }
      }
      else
      {
        ptp_timeout = 0;
      }
      publish_time_topic(pub_data_merged.timestamp_us);
    }
    else
    {
      bool time_published = false;
      for(uint8_t i = 0; i < kLidarCount;i++)
      {
        if (!lidar_publish_enable[i])
        {
          continue;
        }

        if ((i == 0 && pub_data1.point_num == 0) ||
            (i == 1 && pub_data2.point_num == 0) ||
            (i == 2 && pub_data3.point_num == 0) ||
            (i == 3 && pub_data4.point_num == 0))
        {
          continue;
        }

        HascoLidar::MergedPointCloud pub_data;
        append_pointcloud(pub_data, i);
        if (pub_data.pointcloud.empty())
        {
          continue;
        }
        switch (i)
        {
          case 0: pub_data.timestamp_us = pub_data1.timestamp_us; break;
          case 1: pub_data.timestamp_us = pub_data2.timestamp_us; break;
          case 2: pub_data.timestamp_us = pub_data3.timestamp_us; break;
          case 3: pub_data.timestamp_us = pub_data4.timestamp_us; break;
          default: break;
        }

        sensor_msgs::msg::PointCloud2 cloud;
        if (hasco_lidar_.precision_mode == 1)
        {
          publish_pointcloud2int16(pub_data, cloud); //
        }
        else
        {
          publish_pointcloud2(pub_data, cloud); //
        }
        switch (i)
        {
          case 0:
            if (hasco_lidar_.pointscloud_publisher_1) hasco_lidar_.pointscloud_publisher_1->publish(cloud);
            break;
          case 1:
            if (hasco_lidar_.pointscloud_publisher_2) hasco_lidar_.pointscloud_publisher_2->publish(cloud);
            break;
          case 2:
            if (hasco_lidar_.pointscloud_publisher_3) hasco_lidar_.pointscloud_publisher_3->publish(cloud);
            break;
          case 3:
            if (hasco_lidar_.pointscloud_publisher_4) hasco_lidar_.pointscloud_publisher_4->publish(cloud);
            break;
          default:
            break;
        }
        if (!time_published)
        {
          publish_time_topic(pub_data.timestamp_us);
          time_published = true;
        }
      }
    }
  }
}

void HascoLidar::diagnostics_thread(void)
{
  int16_t sockfd = create_socket(hasco_lidar_.config_port);
  socket_fd_diag.store(sockfd);  // 保存socket文件描述符
  if(sockfd < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1028 create diagnostics socket error");
    diagnostic_msgs::msg::DiagnosticStatus status;
    hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", hasco_lidar_.config_port, "Critical - Fail to create diagnostics socket", "1", &status);
    diag_array.status.push_back(status);
    // hasco_lidar_.clear_diagnostics("lidar service diagnostics info", config_port, &status);
    return_flag = true;
  }
  rclcpp::Time now = clock->now();
  int64_t socket_timeout = now.nanoseconds();
  int64_t socket_len_error = now.nanoseconds();
  struct sockaddr_in client_addr;
  socklen_t client_len = sizeof(client_addr);
  uint8_t diagnostics_level = 0;
  
  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: start diagnostics service.");

  while (rclcpp::ok())
  {
    
    diagnostic_msgs::msg::DiagnosticStatus status;
    int16_t ret = 0;
    uint8_t packet_data[10] = {0};
    ret = recvfrom(sockfd, packet_data, sizeof(packet_data), 0, (struct sockaddr *)&client_addr, &client_len);
    char ip_str[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &(client_addr.sin_addr), ip_str, INET_ADDRSTRLEN);
    std::string ip_to_string(ip_str);
    if (ret == diagnostics_packet_length)
    {
      now = clock->now();
      socket_timeout = now.nanoseconds();
      socket_len_error = now.nanoseconds();
      diagnostics_level = diagnostics_service(packet_data, &status);
      // char ip_str[INET_ADDRSTRLEN];
      // inet_ntop(AF_INET, &(client_addr.sin_addr), ip_str, INET_ADDRSTRLEN);
      // std::string ip_to_string(ip_str);

      if (diagnostics_level > 0)
      {
        RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: lidar ip: %s", ip_to_string.c_str());
        RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: diagnostics_level: %d", (uint16_t)diagnostics_level);
      }

      status.name = "lidar module diagnostics info";
      status.hardware_id = ip_to_string.c_str();
      if(status.level != diagnostic_msgs::msg::DiagnosticStatus::OK)
      {
        std::unique_lock<std::mutex> lock(mtx);
        diag_array.status.push_back(status);
        lock.unlock();
      }
      
    }
    else if (ret > 0)
    {
      now = clock->now();
      if((now.nanoseconds() - socket_len_error) > DIAG_FAULT_PERIOD_TH) {
        RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1029 safety packets length is error. ret: %d", ret);
        hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", config_port, "Critical - Safety packets length is incorrect", "1", &status);
        std::unique_lock<std::mutex> lock(mtx);
        diag_array.status.push_back(status);
        lock.unlock();
        socket_len_error = now.nanoseconds();
      }
      socket_timeout = now.nanoseconds();
    }
    else
    {
      now = clock->now();
      if ((now.nanoseconds() - socket_timeout) > DIAG_FAULT_PERIOD_TH)
      {
        RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1030 safety socket timeout");
        hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", config_port, "Critical - Safety socket timeout", "1", &status);
        std::unique_lock<std::mutex> lock(mtx);
        diag_array.status.push_back(status);
        lock.unlock();
        socket_timeout = now.nanoseconds();
      }
      // socket_len_error = now.nanoseconds();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

void MainNode::diagnostics_publish_thread()
{
  rclcpp::Time now = hasco_lidar_.clock->now();
  diag_array.header.stamp = now;
  diag_array.header.frame_id = "monitor_system";

  if(status1.level != diagnostic_msgs::msg::DiagnosticStatus::OK)
  {
    std::unique_lock<std::mutex> lock(mtx);
    diag_array.status.push_back(status1);
    lock.unlock();
  }
  hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port1, &status1);

  if(status2.level != diagnostic_msgs::msg::DiagnosticStatus::OK)
  {
    std::unique_lock<std::mutex> lock(mtx);
    diag_array.status.push_back(status2);
    lock.unlock();
  }
  hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port2, &status2);

  if(status3.level != diagnostic_msgs::msg::DiagnosticStatus::OK)
  {
    std::unique_lock<std::mutex> lock(mtx);
    diag_array.status.push_back(status3);
    lock.unlock();
  }
  hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port3, &status3);

  if(status4.level != diagnostic_msgs::msg::DiagnosticStatus::OK)
  {
    std::unique_lock<std::mutex> lock(mtx);
    diag_array.status.push_back(status4);
    lock.unlock();
  }
  hasco_lidar_.clear_diagnostics("lidar service diagnostics info", hasco_lidar_.port4, &status4);
  
  hasco_lidar_.lidar_diagnostics_publisher->publish(diag_array);

  std::unique_lock<std::mutex> lock(mtx);
  diag_array.status.clear();
  lock.unlock();
}

void signal_handler(int signum)
{
  std::cout << "Interrupt signal (" << signum << ") recevied." << std::endl;
  shutdown_requested.store(true);
  rclcpp::shutdown();
}

int main(int argc, char **argv)
{
  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: start");
  rclcpp::init(argc, argv);

  uint16_t port1 = 8080;
  uint16_t port2 = 8080;
  uint16_t port3 = 8080;
  uint16_t port4 = 8080;
  uint16_t config_port = 8081;
  uint16_t packets_num = 288;
  uint16_t echo_mode = 1;
  std::string calibration_file = "install/lidar_service/lib/lidar_service/calibration_S62.csv";
  std::string parameter_config = "install/lidar_service_4lidars/share/lidar_service_4lidars/parameter_config.json";
  std::string diagnostics_list = "install/lidar_service_4lidars/share/lidar_service_4lidars/diagnostics_list.json";
  bool tf_mode = false;
  float min_x = 0;
  float tof_factor = 32.0;
  double tof_sub_factor = 1.0;
  uint16_t pixel_row = 144;
  uint16_t pixel_col = 192;
  uint16_t config_packet_length = 93;
  uint16_t diagnostics_packet_length = 10;
  uint16_t precision_mode_index = 91;
  uint16_t safety_status_index = 22;
  uint16_t sample_mode_index = 85;
  std::string topic_name_merged = "point_cloud_hasco_4lidars";
  std::string topic_name_lidar1 = "point_cloud_hasco1";
  std::string topic_name_lidar2 = "point_cloud_hasco2";
  std::string topic_name_lidar3 = "point_cloud_hasco3";
  std::string topic_name_lidar4 = "point_cloud_hasco4";
  std::string topic_name_lidar_diagnostics = "lidar_diagnostics_hasco";
  bool if_use_config_packets = false;
  bool if_use_merged_topic_name = false;
  uint16_t point_num_in_packet_length_defined = 96;
  uint8_t precision_mode_defined = 0;
  uint16_t pixel_col_upper = 255;
  uint16_t pixel_col_lower = 0;
  bool if_multi = true;
  bool if_use_algo = false;



  // auto node_handle = std::make_shared<rclcpp::Node>("lidar_service_4lidars");
  auto node_handle = std::make_shared<MainNode>();

  node_handle->declare_parameter("port1", port1);
  node_handle->declare_parameter("port2", port2);
  node_handle->declare_parameter("port3", port3);
  node_handle->declare_parameter("port4", port4);
  node_handle->declare_parameter("config_port", config_port);
  node_handle->declare_parameter("packets_num", packets_num);
  node_handle->declare_parameter("echo_mode", echo_mode);
  node_handle->declare_parameter("calibration_file", calibration_file);
  node_handle->declare_parameter("parameter_config", parameter_config);
  node_handle->declare_parameter("diagnostics_list", diagnostics_list);
  node_handle->declare_parameter("pixel_row", pixel_row);
  node_handle->declare_parameter("pixel_col", pixel_col);
  node_handle->declare_parameter("tof_factor", tof_factor);
  node_handle->declare_parameter("tof_sub_factor", tof_sub_factor);
  node_handle->declare_parameter("min_x", min_x);
  node_handle->declare_parameter("tf_mode", tf_mode);
  node_handle->declare_parameter("config_packet_length", config_packet_length);
  node_handle->declare_parameter("diagnostics_packet_length", diagnostics_packet_length);
  node_handle->declare_parameter("precision_mode_index", precision_mode_index);
  node_handle->declare_parameter("sample_mode_index", sample_mode_index);
  node_handle->declare_parameter("safety_status_index", safety_status_index);
  node_handle->declare_parameter("point_num_in_packet_length_defined", point_num_in_packet_length_defined);
  node_handle->declare_parameter("precision_mode_defined", precision_mode_defined);
  node_handle->declare_parameter("if_use_config_packets", if_use_config_packets);
  node_handle->declare_parameter("if_use_merged_topic_name", if_use_merged_topic_name);
  node_handle->declare_parameter("topic_name_merged", topic_name_merged);
  node_handle->declare_parameter("topic_name_lidar1", topic_name_lidar1);
  node_handle->declare_parameter("topic_name_lidar2", topic_name_lidar2);
  node_handle->declare_parameter("topic_name_lidar3", topic_name_lidar3);
  node_handle->declare_parameter("topic_name_lidar4", topic_name_lidar4);
  node_handle->declare_parameter("topic_name_lidar_diagnostics", topic_name_lidar_diagnostics);
  node_handle->declare_parameter("pixel_col_upper", pixel_col_upper);
  node_handle->declare_parameter("pixel_col_lower", pixel_col_lower);
  node_handle->declare_parameter("if_multi", if_multi);
  node_handle->declare_parameter("if_use_algo", if_use_algo);

  node_handle->get_parameter<uint16_t>("port1", port1);
  node_handle->get_parameter<uint16_t>("port2", port2);
  node_handle->get_parameter<uint16_t>("port3", port3);
  node_handle->get_parameter<uint16_t>("port4", port4);
  node_handle->get_parameter<uint16_t>("config_port", config_port);
  node_handle->get_parameter<uint16_t>("packets_num", packets_num);
  node_handle->get_parameter<uint16_t>("echo_mode", echo_mode);
  node_handle->get_parameter<std::string>("calibration_file", calibration_file);
  node_handle->get_parameter<std::string>("parameter_config", parameter_config);
  node_handle->get_parameter<std::string>("diagnostics_list", diagnostics_list);
  node_handle->get_parameter<uint16_t>("pixel_row", pixel_row);
  node_handle->get_parameter<uint16_t>("pixel_col", pixel_col);
  node_handle->get_parameter<float>("tof_factor", tof_factor);
  node_handle->get_parameter<double>("tof_sub_factor", tof_sub_factor);
  node_handle->get_parameter<float>("min_x", min_x);
  node_handle->get_parameter<bool>("tf_mode", tf_mode);
  node_handle->get_parameter<uint16_t>("config_packet_length", config_packet_length);
  node_handle->get_parameter<uint16_t>("diagnostics_packet_length", diagnostics_packet_length);
  node_handle->get_parameter<uint16_t>("precision_mode_index", precision_mode_index);
  node_handle->get_parameter<uint16_t>("sample_mode_index", sample_mode_index);
  node_handle->get_parameter<uint16_t>("safety_status_index", safety_status_index);
  node_handle->get_parameter<uint16_t>("point_num_in_packet_length_defined", point_num_in_packet_length_defined);
  node_handle->get_parameter<uint8_t>("precision_mode_defined", precision_mode_defined);
  node_handle->get_parameter<bool>("if_use_config_packets", if_use_config_packets);
  node_handle->get_parameter<bool>("if_use_merged_topic_name", if_use_merged_topic_name);
  node_handle->get_parameter<std::string>("topic_name_merged", topic_name_merged);
  node_handle->get_parameter<std::string>("topic_name_lidar1", topic_name_lidar1);
  node_handle->get_parameter<std::string>("topic_name_lidar2", topic_name_lidar2);
  node_handle->get_parameter<std::string>("topic_name_lidar3", topic_name_lidar3);
  node_handle->get_parameter<std::string>("topic_name_lidar4", topic_name_lidar4);
  node_handle->get_parameter<std::string>("topic_name_lidar_diagnostics", topic_name_lidar_diagnostics);
  node_handle->get_parameter<uint16_t>("pixel_col_upper", pixel_col_upper);
  node_handle->get_parameter<uint16_t>("pixel_col_lower", pixel_col_lower);
  node_handle->get_parameter<bool>("if_multi", if_multi);
  node_handle->get_parameter<bool>("if_use_algo", if_use_algo);


  hasco_lidar_.calibration_file = calibration_file;
  hasco_lidar_.pixel_row = pixel_row;
  hasco_lidar_.pixel_col = pixel_col;
  hasco_lidar_.tof_factor = tof_factor;
  hasco_lidar_.sof = tof_sub_factor * 0.149896229;
  hasco_lidar_.min_x = min_x;
  hasco_lidar_.tf_mode = tf_mode;
  hasco_lidar_.packets_num = packets_num * echo_mode;
  hasco_lidar_.echo_mode = echo_mode;
  hasco_lidar_.port1 = port1;
  hasco_lidar_.port2 = port2;
  hasco_lidar_.port3 = port3;
  hasco_lidar_.port4 = port4;
  hasco_lidar_.config_port = config_port;
  hasco_lidar_.config_packet_length = config_packet_length;
  hasco_lidar_.diagnostics_packet_length = diagnostics_packet_length;
  hasco_lidar_.precision_mode_index = precision_mode_index;
  hasco_lidar_.sample_mode_index = sample_mode_index;
  hasco_lidar_.safety_status_index = safety_status_index;
  hasco_lidar_.point_num_in_packet_length_defined = point_num_in_packet_length_defined;
  hasco_lidar_.precision_mode_defined = precision_mode_defined;
  hasco_lidar_.if_use_config_packets = if_use_config_packets;
  hasco_lidar_.if_use_merged_topic_name = if_use_merged_topic_name;
  hasco_lidar_.pixel_col_upper = pixel_col_upper;
  hasco_lidar_.pixel_col_lower = pixel_col_lower;
  hasco_lidar_.if_multi = if_multi;
  hasco_lidar_.if_use_algo = if_use_algo;

  std::ifstream config_file(parameter_config);
  nlohmann::json config;

  if (!config_file.is_open())
  {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1005 can't find parameter_config.json");
    return 0;
  }
  config_file >> config;
  const nlohmann::json& pos1lidar2car_transformMatrix_json = config["pos1lidar2car_transformMatrix"];
  const nlohmann::json& pos2lidar2car_transformMatrix_json = config["pos2lidar2car_transformMatrix"];
  const nlohmann::json& pos3lidar2car_transformMatrix_json = config["pos3lidar2car_transformMatrix"];
  const nlohmann::json& pos4lidar2car_transformMatrix_json = config["pos4lidar2car_transformMatrix"];
  const nlohmann::json& pixel_row_offset_json = config["pixel_row_offset"];
  const nlohmann::json& pixel_col_offset_json = config["pixel_col_offset"];
  const nlohmann::json& downsampling_row_th_json = config["downsampling_row_th"];
  // downsampling_from_top_row_th_json 改为可选字段，后续根据是否存在做不同处理
  const nlohmann::json& downsampling_row_factor_json = config["downsampling_row_factor"];
  const nlohmann::json& downsampling_col_factor_json = config["downsampling_col_factor"];

  for (const auto &item : pos1lidar2car_transformMatrix_json)
  {
    hasco_lidar_.pos1lidar2car_transformMatrix.push_back(item.get<double>());
  }
  for (const auto &item : pos2lidar2car_transformMatrix_json)
  {
    hasco_lidar_.pos2lidar2car_transformMatrix.push_back(item.get<double>());
  }
  for (const auto &item : pos3lidar2car_transformMatrix_json)
  {
    hasco_lidar_.pos3lidar2car_transformMatrix.push_back(item.get<double>());
  }
  for (const auto &item : pos4lidar2car_transformMatrix_json)
  {
    hasco_lidar_.pos4lidar2car_transformMatrix.push_back(item.get<double>());
  }

  for (const auto &item : pixel_row_offset_json)
  {
    hasco_lidar_.pixel_row_offset.push_back(item.get<uint16_t>());
  }
  for (const auto &item : pixel_col_offset_json)
  {
    hasco_lidar_.pixel_col_offset.push_back(item.get<uint16_t>());
  }

  for (const auto &item : downsampling_row_th_json)
  {
    hasco_lidar_.downsampling_row_th.push_back(item.get<uint16_t>());
  }
  
  if (config.contains("downsampling_from_top_row_th"))
  {
    const nlohmann::json& downsampling_from_top_row_th_json = config["downsampling_from_top_row_th"];
    for (const auto &item : downsampling_from_top_row_th_json)
    {
      hasco_lidar_.downsampling_from_top_row_th.push_back(item.get<uint16_t>());
    }
  }
  else
  {
    RCLCPP_WARN(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: can't find downsampling_from_top_row_th in parameter_config.json, use default value 192");
    for (int i = 0; i < 4; i++)
    {
      hasco_lidar_.downsampling_from_top_row_th.push_back(192);
    }
  }
  
  for (const auto &item : downsampling_row_factor_json)
  {
    hasco_lidar_.downsampling_row_factor.push_back(item.get<uint16_t>());
  }
  for (const auto &item : downsampling_col_factor_json)
  {
    hasco_lidar_.downsampling_col_factor.push_back(item.get<uint16_t>());
  }

  auto load_bool_array = [&](const std::string &key, bool *dst, size_t count, bool default_value)
  {
    for (size_t i = 0; i < count; ++i)
    {
      dst[i] = default_value;
    }
    if (config.contains(key) && config[key].is_array())
    {
      const auto &arr = config[key];
      for (size_t i = 0; i < count && i < arr.size(); ++i)
      {
        dst[i] = arr[i].get<bool>();
      }
    }
  };

  load_bool_array("lidar_receive_enable", lidar_receive_enable, kLidarCount, true);
  load_bool_array("lidar_publish_enable", lidar_publish_enable, kLidarCount, true);


  std::ifstream diag_list_file(diagnostics_list);
  nlohmann::json diag_list;

  if (!diag_list_file.is_open())
  {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1031 can't find diagnostics_list.json");
    return 0;
  }
  diag_list_file >> diag_list;
  // const nlohmann::json& critical_fault_list_json = diag_list["critical_fault_list"];
  // const nlohmann::json& major_fault_list_json = diag_list["major_fault_list"];
  const nlohmann::json& minor_fault_list_json = diag_list["fault_list"];

  // for (const auto &item : critical_fault_list_json)
  // {
  //   hasco_lidar_.critical_fault_list.push_back(item.get<std::string>());
  // }
  // for (const auto &item : major_fault_list_json)
  // {
  //   hasco_lidar_.major_fault_list.push_back(item.get<std::string>());
  // }
  for (const auto &item : minor_fault_list_json)
  {
    hasco_lidar_.minor_fault_list.push_back(item.get<std::string>());
  }


  if(hasco_lidar_.init() == false) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: CODE:1004 init error");
    diagnostic_msgs::msg::DiagnosticStatus status;
    hasco_lidar_.set_diagnostics("critical level", "ERROR", "lidar service diagnostics info", config_port, "Critical - Initialization failed", "1", &status);
    diag_array.status.push_back(status);
    // hasco_lidar_.clear_diagnostics("lidar service diagnostics info", config_port, &status);
    hasco_lidar_.lidar_diagnostics_publisher = node_handle->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(topic_name_lidar_diagnostics, 1);
    auto diagnostics_thread_ = std::make_shared<std::thread>(std::bind(&HascoLidar::diagnostics_thread, &hasco_lidar_));
    std::this_thread::sleep_for(std::chrono::seconds(1));
    return 0;
  }

  if(hasco_lidar_.if_multi == true)
  {
    hasco_lidar_.pointscloud_publisher_merged = node_handle->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_merged, rclcpp::SensorDataQoS().keep_last(10));
  } 
  else 
  {
    if (lidar_publish_enable[0]) hasco_lidar_.pointscloud_publisher_1 = node_handle->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_lidar1, rclcpp::SensorDataQoS().keep_last(10));
    if (lidar_publish_enable[1]) hasco_lidar_.pointscloud_publisher_2 = node_handle->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_lidar2, rclcpp::SensorDataQoS().keep_last(10));
    if (lidar_publish_enable[2]) hasco_lidar_.pointscloud_publisher_3 = node_handle->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_lidar3, rclcpp::SensorDataQoS().keep_last(10));
    if (lidar_publish_enable[3]) hasco_lidar_.pointscloud_publisher_4 = node_handle->create_publisher<sensor_msgs::msg::PointCloud2>(topic_name_lidar4, rclcpp::SensorDataQoS().keep_last(10));
  }
  hasco_lidar_.pointscloud_time = node_handle->create_publisher<builtin_interfaces::msg::Time>("pointscloud_time", 1);
  hasco_lidar_.lidar_diagnostics_publisher = node_handle->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(topic_name_lidar_diagnostics, 1);

  sem_init(&semaphore1, 0, 1);
  sem_init(&semaphore2, 0, 1);
  sem_init(&semaphore3, 0, 1);
  sem_init(&semaphore4, 0, 1);
  sem_init(&semaphore_merged, 0, 1);

  std::shared_ptr<std::thread> parse_poll_thread1_;
  std::shared_ptr<std::thread> packets_poll_thread1_;
  std::shared_ptr<std::thread> parse_poll_thread2_;
  std::shared_ptr<std::thread> packets_poll_thread2_;
  std::shared_ptr<std::thread> parse_poll_thread3_;
  std::shared_ptr<std::thread> packets_poll_thread3_;
  std::shared_ptr<std::thread> parse_poll_thread4_;
  std::shared_ptr<std::thread> packets_poll_thread4_;

  if (lidar_receive_enable[0])
  {
    parse_poll_thread1_ = std::make_shared<std::thread>(std::bind(&HascoLidar::parse_thread1, &hasco_lidar_));
    packets_poll_thread1_ = std::make_shared<std::thread>(std::bind(&HascoLidar::packets_thread1, &hasco_lidar_));
  }
  if (lidar_receive_enable[1])
  {
    parse_poll_thread2_ = std::make_shared<std::thread>(std::bind(&HascoLidar::parse_thread2, &hasco_lidar_));
    packets_poll_thread2_ = std::make_shared<std::thread>(std::bind(&HascoLidar::packets_thread2, &hasco_lidar_));
  }
  if (lidar_receive_enable[2])
  {
    parse_poll_thread3_ = std::make_shared<std::thread>(std::bind(&HascoLidar::parse_thread3, &hasco_lidar_));
    packets_poll_thread3_ = std::make_shared<std::thread>(std::bind(&HascoLidar::packets_thread3, &hasco_lidar_));
  }
  if (lidar_receive_enable[3])
  {
    parse_poll_thread4_ = std::make_shared<std::thread>(std::bind(&HascoLidar::parse_thread4, &hasco_lidar_));
    packets_poll_thread4_ = std::make_shared<std::thread>(std::bind(&HascoLidar::packets_thread4, &hasco_lidar_));
  }

  std::shared_ptr<std::thread> merged_poll_thread_;
  if (lidar_receive_enable[0] || lidar_receive_enable[1] || lidar_receive_enable[2] || lidar_receive_enable[3])
  {
    merged_poll_thread_ = std::make_shared<std::thread>(std::bind(&HascoLidar::merged_thread, &hasco_lidar_));
  }
  auto diagnostics_thread_ = std::make_shared<std::thread>(std::bind(&HascoLidar::diagnostics_thread, &hasco_lidar_));

  hasco_lidar_.ret_num = hasco_lidar_.point_num_in_packet_length * 8 + 80;

  RCLCPP_INFO(rclcpp::get_logger("lidar_service_4lidars"), "lidar_service: init done");

  signal(SIGINT, signal_handler);
  signal(SIGTERM, signal_handler);

  rclcpp::spin(node_handle);

  if (!rclcpp::ok() || shutdown_requested.load())
  {
    std::cout << "shutdown" << std::endl;
    
    int16_t fd1 = socket_fd1.load();
    int16_t fd2 = socket_fd2.load();
    int16_t fd3 = socket_fd3.load();
    int16_t fd4 = socket_fd4.load();
    int16_t fd_diag = socket_fd_diag.load();
    
    if (fd1 > 0) {
      hasco_lidar_.safe_close_sockt(fd1);
      std::cout << "lidar_service: closed socket1" << std::endl;
    }
    if (fd2 > 0) {
      hasco_lidar_.safe_close_sockt(fd2);
      std::cout << "lidar_service: closed socket2" << std::endl;
    }
    if (fd3 > 0) {
      hasco_lidar_.safe_close_sockt(fd3);
      std::cout << "lidar_service: closed socket3" << std::endl;
    }
    if (fd4 > 0) {
      hasco_lidar_.safe_close_sockt(fd4);
      std::cout << "lidar_service: closed socket4" << std::endl;
    }
    if (fd_diag > 0) {
      hasco_lidar_.safe_close_sockt(fd_diag);
      std::cout << "lidar_service: closed diagnostics socket" << std::endl;
    }
    
    sem_post(&semaphore1);
    sem_post(&semaphore2);
    sem_post(&semaphore3);
    sem_post(&semaphore4);
    sem_post(&semaphore_merged);
    
    std::cout << "lidar_service: waiting for threads to exit..." << std::endl;
    
    auto wait_for_thread = [](std::shared_ptr<std::thread>& t, const std::string& name) {
      if (t && t->joinable()) {
        auto start = std::chrono::steady_clock::now();
        t->join();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start);
        if (duration.count() > 1000) {
          std::cout << "lidar_service: " << name << " took " << duration.count() << " ms to exit" << std::endl;
        }
      }
    };
    
    wait_for_thread(parse_poll_thread1_, "parse_thread1");
    wait_for_thread(packets_poll_thread1_, "packets_thread1");
    wait_for_thread(parse_poll_thread2_, "parse_thread2");
    wait_for_thread(packets_poll_thread2_, "packets_thread2");
    wait_for_thread(parse_poll_thread3_, "parse_thread3");
    wait_for_thread(packets_poll_thread3_, "packets_thread3");
    wait_for_thread(parse_poll_thread4_, "parse_thread4");
    wait_for_thread(packets_poll_thread4_, "packets_thread4");
    wait_for_thread(merged_poll_thread_, "merged_thread");
    wait_for_thread(diagnostics_thread_, "diagnostics_thread");
    
    std::cout << "lidar_service: resetting publishers..." << std::endl;
    hasco_lidar_.pointscloud_publisher_merged.reset();
    hasco_lidar_.pointscloud_publisher_1.reset();
    hasco_lidar_.pointscloud_publisher_2.reset();
    hasco_lidar_.pointscloud_publisher_3.reset();
    hasco_lidar_.pointscloud_publisher_4.reset();
    hasco_lidar_.pointscloud_time.reset();
    hasco_lidar_.lidar_diagnostics_publisher.reset();
    
    sem_destroy(&semaphore1);
    sem_destroy(&semaphore2);
    sem_destroy(&semaphore3);
    sem_destroy(&semaphore4);
    sem_destroy(&semaphore_merged);
    
    std::cout << "lidar_service: all threads exited, cleanup done" << std::endl;
    
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
  return 0;
}
