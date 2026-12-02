#pragma once
#include <iostream>
#include <fstream>
#include <memory>
#include <queue>
#include <mutex>
#include <thread>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <qxwz/qxids_sdk.h>
#include "imu_type.hpp"
#include "hasco_rtcm_frame.hpp"
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "can_data_reader.hpp"
#include "ESKF/eskf.h"
#include "ESKF/imu_tool.h"
#include "ESKF/wheel_tool.h"

namespace himu
{

#define LOG_DIR "./data/"
#define SERIAL_DEV "/dev/ttyS3"
#define DEFAULT_SERIAL_BAUT (460800)
#define DEFAULT_SERIAL_BAUT_S (B460800)
#define SERIAL_TIME_OUT_MS  (5)
#define IS_DEBUG 0
#define SERIAL_READ_TIMECOUT_MAX_CNT (100)

#define VEC_FROM_ARRAY(v)        v[0],v[1],v[2]
#define MAT_FROM_ARRAY(v)        v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]
#define DV_IMU_STATE_FILEPATH "/tmp/dv_imu_state"
#define DV_IMU_STATE_TIMEOUT_NS (10 * 1000 * 1000)
#define INVALID_VALUE "None"

  class HImuServiceNode : public rclcpp::Node
  {
  public:

    explicit HImuServiceNode(rclcpp::NodeOptions options);
    ~HImuServiceNode() override;

    bool Init();
    void Unit();

    static HImuServiceNode *GetInstance();
  private :
    void HandleData(qxids_char_t* data, size_t len, const qxids_interface_t* sdk_hl);
    double ConvertToDecimalDegrees(double coordinate);
    void HandleQxFrame();
    bool IsValidQxFrameCheckSum(const char * _frm);

    void SetImuData(QXGGATT &_dt, uint64_t &_time);
    bool HandleGgatt(const char *_buf, QXGGATT &_dt, uint64_t &_time);
    bool HandleHyImu(const char *_buf, QXGGATT &_dt, uint64_t &_time);
    bool HandleRmc(char *_buf, QXGGATT &_dt, uint64_t &_time);

    bool RunQxSdk();
    void StopQxSdk();
    int GetQxFrameType(const char * _buf);
    void ChangeFrame(const char *_src, char *_dst);

  private :
    qxids_int32_t ReadSerialData();
    int SetSerialAttr(int fd);

    static qxids_void_t cb_status_response(qxids_int32_t status);
    static qxids_void_t cb_fill_rtcm_data(qxids_char_t const* buf, qxids_size_t len);
    static qxids_void_t cb_fill_agnss_data(qxids_char_t const* buf, qxids_size_t len);
    static qxids_void_t cb_fill_nmea_info(qxids_uint64_t timep, const qxids_char_t* nmea, qxids_size_t len);

    qxids_int32_t send_cmd2mc(qxids_int32_t fd, qxids_char_t const* cmd, qxids_int32_t len);
    qxids_int32_t open_serial_dev(const qxids_char_t* serial_dev);
    void ChangeImuState2DV(bool _valid);

  private :
    std::atomic<qxids_int32_t> rx_fd_ = 0;
    const qxids_interface_t * sdk_hd_ = nullptr;

    // 外部差分与 SDK 二选一；原始 GGA 仍由同一个串口读取线程发布。
    bool hasco_external_ntrip_ = false;
    uint64_t hasco_rtcm_bytes_ = 0;
    uint64_t hasco_rtcm_frames_ = 0;
    uint64_t hasco_rtcm_errors_ = 0;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hasco_gga_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr hasco_rtcm_status_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr hasco_rtcm_sub_;
    void HandleExternalRtcm(std_msgs::msg::UInt8MultiArray::ConstSharedPtr message);
    std::string device_id_;
    std::string device_type_;
    std::string app_key_ = INVALID_VALUE;
    std::string app_secret_ = INVALID_VALUE;

  private :
    uint64_t prv_read_tm_ = 0;
    uint64_t ggat_gap_ = 1000*50;
    uint64_t qx_utc_base_ = 0;
    double qx_imu_base_ = 0.0;
    uint64_t sys_utc_base_ = 0;
    double sys_imu_base_ = 0.0;
    // 工作线程共享的退出标志必须是原子变量。
    std::atomic<bool> runing_{false};
    std::once_flag hasco_stop_once_;
    int8_t cap_start_succ_ = 0;
    int8_t g_acc_auth_succ_ = 0;

    uint64_t tell_time_timeout_ = 90;
    bool use_system_time_ = false;
    uint64_t init_time_ = 0;
    std::queue<std::unique_ptr<SCIData>> qx_frames_;

    std::mutex sci_mtx_;
    std::mutex nav_mtx_;
    std::mutex serial_mtx_;
    std::mutex dv_mtx_;

    std::thread run_sdk_t;
    std::thread hdl_frm_t;
    std::thread read_serial_t_;

    std::thread imu_wheel_t;  //added



    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr nav_pub_;
    std::shared_ptr<CanDataReader> data_can_;
    rclcpp::TimerBase::SharedPtr timer_;
    void transmit_wheel_speed_data();
    void FuseImuAndWheel();   //added


  private:
  // Odometry members (added)

    std::deque<sensor_msgs::msg::Imu> queImu_; 
    std::deque<DataBean> queWheel_;

    std::mutex imu_mutex_, wheel_mutex_;  
    std::shared_ptr<ErrorStateKalmanFilter> eskf_ptr_; 
    std::shared_ptr<IMUTool> imu_flow_ptr_;
    std::shared_ptr<WheelTool> wheel_flow_ptr_;

    std::thread odometry_thread_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    Eigen::Vector3d wheel_posi_ = Eigen::Vector3d::Zero();
    Eigen::Matrix4d extrinT_Imu2Body_ = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d extrinT_Body2Imu_ = Eigen::Matrix4d::Identity();

    IMUData curr_imu_data_;
    GPSData curr_gps_data_;

    const std::string config_file_path_;
    const std::string data_file_path_;

    double acc_noise_, gyro_noise_; //added
    double acc_bias_noise_;
    double gyro_bias_noise_;
    double earth_rotation_speed_;
    double position_error_prior_std_;
    double velocity_error_prior_std_;
    double rotation_error_prior_std_;
    double gps_position_x_std_;
    double gps_position_y_std_;
    double gps_position_z_std_;
    double wheel_radius_;
    double wheel_distance_;

    int pub_interval_;

    bool only_prediction_{false};
    bool use_earth_model_{false};
    bool enable_vis_{false};

    std::string mode_;
    std::string data_folder_;

    std::string imu_topic_;
    std::string odom_topic_;

    ImuDataPtr curr_imu_ptr_{nullptr};
    WheelDataPtr curr_wheel_ptr_{nullptr};

    int imu_type_;
    double arkermann_l_;
    double arkermann_b_;
  };

} // namespace himu