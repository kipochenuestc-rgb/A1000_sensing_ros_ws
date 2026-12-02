
#pragma once
#include <iostream>
#include <string>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include "rclcpp/rclcpp.hpp"
#include <rclcpp/time.hpp>
#include <rclcpp/clock.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

class HascoLidar
{
public:
    static HascoLidar &getInstance()
    {
        static HascoLidar instance;
        return instance;
    }
    typedef struct PointsInfo_Hex
    {
		uint8_t pixel_row;
		uint8_t pixel_column;
		uint8_t reflectivity;
		uint8_t noise;
		uint8_t confidence;
		uint16_t intensity;
		uint16_t radius;
    } RawPointInfo;

    typedef struct PacketsInfo
    {
        RawPointInfo point_data[96];
        uint32_t frame_num;
        uint64_t time_stamp1;
        uint32_t time_stamp2;
        uint16_t lidar_mode;
        uint16_t sub_frame_num;
        uint8_t dist_unit;
        uint8_t factory_info;
        uint8_t return_mode;
    } RawPacketInfo;

    typedef struct FrameInfo
    {
        RawPacketInfo packet_data[512];
        uint32_t frame_num;
    } RawFrameInfo;

    typedef struct FrameInfo_All
    {
        RawFrameInfo frame_data;
    } RawData;

    typedef struct PointsInfo
    {
        float x;
        float y;
        float z;
        float confidence;
		uint8_t reflectivity;
		uint8_t noise;
        uint8_t row;
        uint8_t column;
        uint16_t intensity;
        uint64_t timestamp_us;
    } Point;

    typedef struct PointsCloudInfo
    {
        Point points[49152];
        uint8_t index;
        uint32_t point_num;
        uint32_t frame_num;
        uint64_t timestamp_us;
    } PointCloud;

    typedef struct MergedPointsCloudInfo
    {
        std::vector<PointCloud> pointcloud;
        uint64_t timestamp_us;
    } MergedPointCloud;

    typedef struct Points2Info
    {
        float x;
        float y;
        float z;
        uint8_t intensity;
        uint32_t timestamp_us;
    } Point2;

    typedef struct Points2Int16Info
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t intensity;
        uint8_t index;
    } Point2Int16;

    #define INDEX_OFFSET 42
    #define FAULT_PERIOD_TH 1000000000
    #define DIAG_FAULT_PERIOD_TH 5000000000

    std::string calibration_file = "";
    bool tf_mode = false;
    uint16_t echo_mode = 0;
    float min_x = 0;
    double tof_factor = 0;
    double sof = 0;
    uint16_t pixel_row = 0;
    uint16_t pixel_col = 0;
    uint32_t points_size = 0;
    uint16_t packets_num = 0;
    uint16_t config_port = 0;
    uint16_t port1 = 0;
    uint16_t port2 = 0;
    uint16_t port3 = 0;
    uint16_t port4 = 0;
    uint8_t precision_mode = 0;
    uint16_t sample_mode = 1;
    uint16_t point_num_in_packet_length = 96;
    uint16_t config_packet_length = 93;
    uint16_t diagnostics_packet_length = 10;
    uint16_t precision_mode_index = 91;
    uint16_t sample_mode_index = 85;
    uint16_t safety_status_index = 22;
    bool if_use_config_packets = false;
    bool if_use_merged_topic_name = false;
    uint16_t point_num_in_packet_length_defined = 96;
    uint8_t precision_mode_defined = 0;
    uint16_t ret_num = 0;
    uint16_t pixel_col_upper = 255;
    uint16_t pixel_col_lower = 0;
    bool if_multi = true;
    bool if_use_algo = false;

    double calibration_x[1][204][268] = {0};
    double calibration_y[1][204][268] = {0};
    double calibration_z[1][204][268] = {0};

    std::vector<double> pos1lidar2car_transformMatrix;
    std::vector<double> pos2lidar2car_transformMatrix;
    std::vector<double> pos3lidar2car_transformMatrix;
    std::vector<double> pos4lidar2car_transformMatrix;

    std::vector<uint16_t> pixel_row_offset;
    std::vector<uint16_t> pixel_col_offset;
    std::vector<uint16_t> downsampling_row_th;
    std::vector<uint16_t> downsampling_from_top_row_th;
    std::vector<uint16_t> downsampling_row_factor;
    std::vector<uint16_t> downsampling_col_factor;

    std::vector<std::string> critical_fault_list;
    std::vector<std::string> major_fault_list;
    std::vector<std::string> minor_fault_list;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointscloud_publisher_merged;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointscloud_publisher_1;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointscloud_publisher_2;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointscloud_publisher_3;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointscloud_publisher_4;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr lidar_diagnostics_publisher;

    rclcpp::Publisher<builtin_interfaces::msg::Time>::SharedPtr pointscloud_time;
    rclcpp::Clock::SharedPtr clock = rclcpp::Clock::make_shared();
   
    bool init(void);
    int16_t safe_close_sockt(int16_t sockfd);
    int16_t create_socket(uint32_t port);
    void get_raw_data(uint8_t packet_data[], RawPacketInfo *packet_info);
    void parse_data(RawData &frame_lidar, std::vector<double> lidar2car_array, uint16_t pixel_row_offset, uint16_t pixel_col_offset, uint16_t downsampling_row_th, uint16_t downsampling_row_factor, uint16_t downsampling_col_factor, uint16_t pixel_col_upper, uint16_t pixel_col_lower, uint16_t downsampling_from_top_row_th, PointCloud *data);
    void init_pointcloud2_header(sensor_msgs::msg::PointCloud2 &cloud);
    void publish_pointcloud2(MergedPointCloud &data,sensor_msgs::msg::PointCloud2 &cloud);
    void init_pointcloud2int16_header(sensor_msgs::msg::PointCloud2 &cloud);
    void publish_pointcloud2int16(MergedPointCloud &data,sensor_msgs::msg::PointCloud2 &cloud);
    uint8_t diagnostics_service(uint8_t packet_data[], diagnostic_msgs::msg::DiagnosticStatus *status);
    void set_diagnostics(std::string message, std::string level, std::string name, uint16_t port, std::string key, std::string value, diagnostic_msgs::msg::DiagnosticStatus *status);
    void clear_diagnostics(std::string name, uint16_t port, diagnostic_msgs::msg::DiagnosticStatus *status);
    void parse_thread1(void);
    void packets_thread1(void);
    void parse_thread2(void);
    void packets_thread2(void);
    void parse_thread3(void);
    void packets_thread3(void);
    void parse_thread4(void);
    void packets_thread4(void);
    void merged_thread(void);
    void diagnostics_thread(void);
    std::vector<std::string> splitString(const std::string& str, char delimiter);
    
    


private:
    HascoLidar() {}
    HascoLidar(const HascoLidar &) = delete;
    HascoLidar &operator=(const HascoLidar &) = delete;
    ~HascoLidar() = default;

   
};

class MainNode : public rclcpp::Node
{
public:
    MainNode() : Node("lidar_service_4lidars")
    {
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&MainNode::diagnostics_publish_thread, this)
        );
    }

private:
    void diagnostics_publish_thread();

    rclcpp::TimerBase::SharedPtr timer_;
};
