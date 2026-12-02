#include "himu_service_node.hpp"

#include <iostream>
#include <sys/stat.h>
#include <fcntl.h>
#include <termios.h>
#include <chrono>
#include <unistd.h>
#include <sstream>
#include <cerrno>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/static_transform_broadcaster.h"

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2_msgs/msg/tf_message.hpp"
#include <tf2_eigen/tf2_eigen.hpp>
#include <sys/ioctl.h>
#include <linux/serial.h>

#include <Eigen/Eigen>
#include <Eigen/Dense>
#include "common.h"
#include "ESKF/common_tool.h"
#include "imu_type.hpp"

//2023-1-1
#define SYS_MIN_UTC_US (1672430400000000)
#define SERIAL_TXRX_MIN_TIME_US (200)
#define UTC_SYNC_MAX_COUNT (5)

namespace himu
{
  HImuServiceNode *g_imu_srv = nullptr;
  std::string g_debug_dump_path;
  static FILE *g_dump_file = NULL;
  int g_debug_type = 0;

  ///////////////////////
  uint64_t GetTickCount()
  {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now); // 或者使用 CLOCK_BOOTTIME
    return now.tv_sec;
  }

  inline uint64_t now_us()
  {
    timeval tv;
    (void)gettimeofday(&tv, NULL);
    return (uint64_t)(tv.tv_sec * 1000000 + tv.tv_usec);
  }

  uint64_t GetGmtoOff()
  {
    static uint64_t ret = 0;
    if (ret == 0)
    {
      time_t crt_t;
      time(&crt_t);
      auto l_t = localtime(&crt_t);
      ret = l_t->tm_gmtoff;
    }
    return ret;
  }

  void __imudebug(uint32_t type, const char *format, ...)
  {
    if (g_debug_dump_path.empty() || (((g_debug_type & type) == 0)))
    {
      return;
    }
    if (g_dump_file == NULL)
    {
      char filename[512] = {0};
      snprintf(filename, sizeof(filename), "%s/imu_dump_%d.txt", g_debug_dump_path.c_str(), getpid());
      g_dump_file = fopen(filename, "w");
      if (g_dump_file == NULL)
      {
        std::cout << "Error : to open file :" << filename << "error=" << errno << std::endl;
        return;
      }
    }
    va_list ap;
    char log[1024] = "";
    va_start(ap, format);
    vsprintf(log, format, ap);
    va_end(ap);
    fprintf(g_dump_file, "%s", log);
  }

  /*QX time to UTC*/
  uint64_t QxTime2UTC_us(QXGGATT &_dt)
  {
    static char cnow_day[8] = {0};
    static uint64_t unow_day_s = 0;

    struct tm tmi;
    memset((void *)&tmi, 0, sizeof(tmi));
    if (memcmp(cnow_day, _dt.Date, sizeof(cnow_day)) != 0)
    {
      std::cout << "== QxTime2UTC date=" << _dt.Date << ",time=" << _dt.UTCtime << std::endl;
      if (3 > sscanf(_dt.Date, "%2d%2d%2d", &tmi.tm_mday, &tmi.tm_mon, &tmi.tm_year))
      {
        return 0;
      }
      tmi.tm_mon = tmi.tm_mon - 1;
      tmi.tm_year = tmi.tm_year - 1900 + 2000;

      tmi.tm_isdst = -1; // 表示不确定是否处于夏令时，由 mktime() 函数根据系统设置自动判断
      time_t unixtime = mktime(&tmi);
      if (unixtime == -1)
      {
        return 0;
      }
      unow_day_s = unixtime;
      memcpy(cnow_day, _dt.Date, sizeof(cnow_day));
    }

    uint32_t ms = 0;
    if (4 > sscanf(_dt.UTCtime, "%2d%2d%2d.%u", &tmi.tm_hour, &tmi.tm_min, &tmi.tm_sec, &ms))
    {
      return 0;
    }
    // 将秒转换为毫秒，并加上毫秒部分
    return ((unow_day_s + tmi.tm_hour * 3600 + tmi.tm_min * 60 + tmi.tm_sec) * 1000 + ms) * 1000;
  }

  //////////////////////////////////////////////////
  HImuServiceNode::HImuServiceNode(rclcpp::NodeOptions options) : Node("himu_service", options.allow_undeclared_parameters(true)
                                                                                           .automatically_declare_parameters_from_overrides(true))
  {
    g_imu_srv = this;
  }

  HImuServiceNode::~HImuServiceNode()
  {
    Unit();
    g_imu_srv = nullptr;
  }

  void HImuServiceNode::Unit()
  {
    std::call_once(hasco_stop_once_, [this]() {
      runing_.store(false);
      if (timer_) timer_->cancel();
      // 串口是非阻塞读取；底盘接收设置了超时，先等线程离开再销毁资源。
      for (auto *worker : {&read_serial_t_, &hdl_frm_t, &imu_wheel_t, &run_sdk_t}) {
        if (worker->joinable()) worker->join();
      }
      if (data_can_) {
        data_can_->Stop();
        data_can_.reset();
      }
      StopQxSdk();
      const auto fd = rx_fd_.exchange(0);
      if (fd > 0) close(fd);
      RCLCPP_INFO(get_logger(), "IMU 采集线程和串口已关闭");
    });
  }

  HImuServiceNode *HImuServiceNode::GetInstance()
  {
    return g_imu_srv;
  }

  bool HImuServiceNode::Init()
  {
    std::vector<double> vecImu2Body_offset;
    data_can_ = std::make_shared<CanDataReader>();
    data_can_->start(shared_from_this());

    timer_ = this->create_wall_timer(std::chrono::milliseconds(10), std::bind(&HImuServiceNode::transmit_wheel_speed_data, this));
    int gps_fps = 20;

    std::string imu_name="Data_IMU";
    std::string gps_name="Data_GPS";
    get_parameter<std::string>("app_key", app_key_);
    get_parameter<std::string>("app_secret", app_secret_);
    get_parameter<std::string>("device_type", device_type_);
    try {
      get_parameter<std::string>("device_id", device_id_);
    } catch(...) {
      std::cout << "Error : fail to read device_id !!!" << std::endl;
      device_id_ = INVALID_VALUE;
    }
    get_parameter<std::string>("imu_name", imu_name);
    get_parameter<std::string>("gps_name", gps_name);
    get_parameter<int>("gps_fps", gps_fps);
    get_parameter<int>("debug_type", g_debug_type);
    get_parameter<std::string>("debug_dump_path", g_debug_dump_path);
    uint32_t time_s = 90;
    try {
      get_parameter<uint32_t>("tell_time_timeout", time_s);
    } catch(...) {
      std::cout << "Error : fail to read tell_time_timeout !!!" << std::endl;
    }
    tell_time_timeout_ = time_s;
    init_time_ = GetTickCount();

    RCLCPP_INFO(this->get_logger(), "debug_type: %d, debug_dump_path: %s", g_debug_type, g_debug_dump_path.c_str());
    RCLCPP_INFO(this->get_logger(), "init_time: %ld, tell_time_timeout: %ld", init_time_, tell_time_timeout_);

    // added
    get_parameter<int>("imu_type", imu_type_);
    get_parameter<double>("wheel_radius", wheel_radius_);
    get_parameter<double>("wheel_distance", wheel_distance_);
    get_parameter<double>("earth_rotation_speed", earth_rotation_speed_);
    get_parameter<double>("position_error_prior_std", position_error_prior_std_);
    get_parameter<double>("velocity_error_prior_std", velocity_error_prior_std_);
    get_parameter<double>("rotation_error_prior_std", rotation_error_prior_std_);
    get_parameter<double>("gyro_bias_noise", gyro_bias_noise_);
    get_parameter<double>("acc_bias_noise", acc_bias_noise_);
    get_parameter<double>("gps_position_x_std", gps_position_x_std_);
    get_parameter<double>("gps_position_y_std", gps_position_y_std_);
    get_parameter<double>("gps_position_z_std", gps_position_z_std_);
    get_parameter<double>("gyro_noise", gyro_noise_);
    get_parameter<double>("acc_noise", acc_noise_);

    RCLCPP_INFO(get_logger(), "33333333333333333:");
    get_parameter<std::vector<double>>("extrinT_Imu2Body", vecImu2Body_offset);
    get_parameter<std::string>("odom_topic", odom_topic_);

    std::string chassis_type = "";
    get_parameter<std::string>("chassis_type", chassis_type);
    if (chassis_type == "DR5" || chassis_type == "DR5_V") {
      arkermann_l_ = 0.95;
      arkermann_b_ = 0.726;
    } else if (chassis_type == "CR3") {
      arkermann_l_ = 1.01;
      arkermann_b_ = 0.86;
    }

    RCLCPP_INFO(this->get_logger(), "arkermann_l_: %lf, arkermann_b_: %lf", arkermann_l_, arkermann_b_);

    Eigen::Vector3d eig_Imu2Body_offset;
    eig_Imu2Body_offset << VEC_FROM_ARRAY(vecImu2Body_offset);
    extrinT_Imu2Body_.block<3, 1>(0, 3) = eig_Imu2Body_offset;
    extrinT_Body2Imu_ = extrinT_Imu2Body_.inverse();

    RCLCPP_INFO(this->get_logger(), "acc_noise: %lf, gyro_noise: %lf", acc_noise_, gyro_noise_);
    RCLCPP_INFO(this->get_logger(), "acc_bias_noise: %lf, gyro_bias_noise: %lf", acc_bias_noise_, gyro_bias_noise_);

    RCLCPP_INFO(this->get_logger(), "pvq std err: %lf, %lf, %lf",
            position_error_prior_std_, velocity_error_prior_std_, rotation_error_prior_std_);

    RCLCPP_INFO(this->get_logger(), "use earth model: %d, only_prediction: %d, enable_vis: %d", 
            use_earth_model_, only_prediction_, enable_vis_);

    RCLCPP_INFO(this->get_logger(), "imu_topic: %s, gps_topic: %s, type: %d, odom_topic: %s", 
            imu_name.c_str(), gps_name.c_str(), imu_type_, odom_topic_.c_str());
    // RCLCPP_INFO(this->get_logger(), "odom_pub_freq: %d", odom_pub_freq);
    RCLCPP_INFO(this->get_logger(), "wheel_radius: %lf, wheel_distance: %lf", wheel_radius_, wheel_distance_);
    RCLCPP_INFO(this->get_logger(), "extrinT_Imu2Body_: %lf, %lf, %lf", eig_Imu2Body_offset.x(), eig_Imu2Body_offset.y(), eig_Imu2Body_offset.z());

    imu_flow_ptr_ = std::make_shared<IMUTool>(static_cast<ImuType>(imu_type_));
    wheel_flow_ptr_ = std::make_shared<WheelTool>(wheel_radius_, wheel_distance_);

    eskf_ptr_ = std::make_shared<ErrorStateKalmanFilter>(earth_rotation_speed_);
    eskf_ptr_->SetCovarianceP(position_error_prior_std_, velocity_error_prior_std_, rotation_error_prior_std_,
                              gyro_bias_noise_, acc_bias_noise_);

    eskf_ptr_->SetCovarianceR(gps_position_x_std_, gps_position_y_std_, gps_position_z_std_);
    eskf_ptr_->SetCovarianceQ(gyro_noise_, acc_noise_);

    eskf_ptr_->SetUse_earth_model_flag(false);
    eskf_ptr_->SetWheelDistance(wheel_distance_);
    eskf_ptr_->SetChassisParam(arkermann_l_, arkermann_b_);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::SensorDataQoS());

    ggat_gap_ = ((1000 * 1000) / gps_fps) - 2000;
    runing_ = true;
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_name, rclcpp::SensorDataQoS().keep_last(500));
    nav_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(gps_name, rclcpp::SensorDataQoS().keep_last(500));
    
    get_parameter_or<bool>("external_ntrip", hasco_external_ntrip_, false);
    if (hasco_external_ntrip_) {
      hasco_gga_pub_ = create_publisher<std_msgs::msg::String>("/gnss/nmea_gga", rclcpp::SensorDataQoS().keep_last(1));
      hasco_rtcm_status_pub_ = create_publisher<std_msgs::msg::String>("/gnss/receiver/rtcm_status", 10);
      hasco_rtcm_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
          "/gnss/rtcm", rclcpp::QoS(20).reliable(),
          [this](std_msgs::msg::UInt8MultiArray::ConstSharedPtr message) { HandleExternalRtcm(message); });
      RCLCPP_INFO(get_logger(), "外部 NTRIP 模式：发布原始 GGA，通过现有串口互斥通道写入有效 RTCM 帧");
    }
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    if (open_serial_dev(SERIAL_DEV) != 0)
    {
      RCLCPP_ERROR(get_logger(), "open_serial_dev FAIL");
      return false;
    }
    RCLCPP_INFO(get_logger(), "open_serial_dev OK,now=%ld",now_us());

    std::thread rx([this]
                   { RunQxSdk(); });
    run_sdk_t = std::move(rx);
    std::thread srl([this]
                    { ReadSerialData(); });
    read_serial_t_ = std::move(srl);
    std::thread tx([this]
                   { HandleQxFrame(); });
    hdl_frm_t = std::move(tx);

    std::thread im([this]
                   { FuseImuAndWheel(); }); // added thread
    imu_wheel_t = std::move(im);


    RCLCPP_INFO(get_logger(), "imu_version:0.1.3 20260204 12:00!");
    PRT(DUMP_LOG_TYPE_ALL,"imu_version:0.1.3 20260204 12:00\r\n");
    return true;
  }

  void HImuServiceNode::HandleData(qxids_char_t *data, size_t len, const qxids_interface_t *sdk_hl)
  {
    static char buf[BUF_SIZE] = {0};
    static unsigned int buf_index = 0;
    uint64_t now_t = now_us();

    if ((sizeof(buf) - strlen(buf)) < len)
    {
      memset(buf, 0, sizeof(buf));
      buf_index = 0;
    }
    for (size_t i = 0; i < len; i++)
    {
      if (((data[i] == '\n') || (data[i] == '$')) && (buf_index > 7))
      {
        if (data[i] == '\n')
        {
          if (buf[buf_index - 1] != '\r')
          {
            buf[buf_index++] = '\r';
          }
          buf[buf_index++] = '\n';
        }
        buf[buf_index] = 0; // 添加字符串结束符
        PRT(DUMP_LOG_TYPE_READBUF, "read;%s", buf);
        // Publish checksum-valid GN/GP GGA before vendor empty-UTC filtering.
        // The NTRIP client still validates quality, coordinates and freshness.
        if (hasco_gga_pub_ &&
            (strncmp(buf, "$GNGGA,", 7) == 0 || strncmp(buf, "$GPGGA,", 7) == 0) &&
            IsValidQxFrameCheckSum(buf)) {
          std_msgs::msg::String message;
          message.data = buf;
          hasco_gga_pub_->publish(message);
        }
        auto type = GetQxFrameType(buf);
        if (type > -1) {
          prv_read_tm_ = now_t;
          if (type == QX_FRAME_TYPE_GNGGA) {
            buf[buf_index] = 0;// 添加字符串结束符
            if (sdk_hl != nullptr) {
              (void)sdk_hl->inject_gnss_data(buf, strlen(buf));
            }
          } else if (type == QX_FRAME_TYPE_RMC) {
            QXGGATT qx_data;
            memset(&qx_data, 0, sizeof(qx_data));
            (void)HandleRmc(buf, qx_data, now_t);
          } else {
            auto sci_dt = std::make_unique<SCIData>();
            memcpy(sci_dt->data, buf, strlen(buf));
            sci_dt->length = strlen(buf);
            sci_dt->time = now_t;
            sci_dt->frm_type = type;
            {
              std::lock_guard<std::mutex> lock(sci_mtx_);
              qx_frames_.push(std::move(sci_dt));
            }
          }
        }
        memset(buf, 0, BUF_SIZE); // 清空buf
        buf_index = 0;
      }
      buf[buf_index++] = data[i];
      if ((buf_index < 3) && (data[i] == '\n'))
      {
        memset(buf, 0, BUF_SIZE); // 清空buf
        buf_index = 0;
      }
    }
  }

  bool HImuServiceNode::RunQxSdk()
  {
    if (hasco_external_ntrip_) {
      RCLCPP_INFO(get_logger(), "外部 NTRIP 模式已启用，不启动千寻 SDK");
      return true;
    }
    auto sdk_hd = get_qxids_interface(sizeof(qxids_interface_t));
    if (sdk_hd == nullptr) {
      RCLCPP_ERROR(get_logger(), "Fail to get file and lib!");
      return false;
    }
    if ((device_id_.compare(INVALID_VALUE) == 0) || (app_secret_.compare(INVALID_VALUE) == 0)) {
      RCLCPP_INFO(get_logger(), "invalid device_id, so to leave RunQxSdk!!!");
      return true;
    }
    qxids_callbacks_t rx_cbs_;
    rx_cbs_.size = sizeof(qxids_callbacks_t);
    rx_cbs_.fill_nmea_info = cb_fill_nmea_info;
    rx_cbs_.fill_rtcm_data = cb_fill_rtcm_data;
    rx_cbs_.fill_agnss_data = cb_fill_agnss_data;
    rx_cbs_.status_response = cb_status_response;

    qxids_config_t cfg;  // default config of QX SDK.
    cfg.size           = sizeof(qxids_config_t);
    cfg.log_mode       = QXIDS_LOG_DISABLED; /* QXIDS_LOG_CONSOLE | QXIDS_LOG_FILE */
    cfg.log_level      = QXIDS_LOG_E;
    cfg.key_type       = QXIDS_KEY_TYPE_AK;
    sprintf(cfg.app_key, "%s", app_key_.c_str());
    sprintf(cfg.app_secret, "%s", app_secret_.c_str());
    sprintf(cfg.device_id, "%s", device_id_.c_str());
    sprintf(cfg.device_type, "%s", device_type_.c_str());
    sprintf(cfg.log_dir, "%s", LOG_DIR);
    RCLCPP_INFO(get_logger(), "千寻 SDK 配置已加载，认证信息不写入日志");

    qxids_int32_t rslt = sdk_hd->init(&rx_cbs_, &cfg);
    int32_t retry_cnt = 0;
    while ((runing_ == true) && (rslt != QXIDS_OK)) {
      retry_cnt++;
      sleep(1);
      if (retry_cnt < 20) {
        RCLCPP_ERROR(get_logger(), "Error : SDK init failed rslt=%d, retry...",rslt);
        rslt = sdk_hd->init(&rx_cbs_, &cfg);
      }
    }

    if (runing_ == false) {
      RCLCPP_INFO(get_logger(), "leave RunQxSdk");
      return false;
    }
    
    RCLCPP_INFO(get_logger(), "QxSDK version: %s ", sdk_hd->get_ver_info());
    sdk_hd_ = sdk_hd;
    int wait_cnt = 0;
    while ((g_acc_auth_succ_ == 0) && runing_ == true)
    {
      if (++wait_cnt > 10) {
        RCLCPP_INFO(get_logger(), "waiting for auth succ...");
        wait_cnt = 0;
      }
      sleep(1);
    }

    if (runing_ == false) {
      RCLCPP_INFO(get_logger(), "leave RunQxSdk");
      return false;
    }

    auto ret = sdk_hd_->assist_eph_request(QXWZ_IDS_SAT_SYS_GPS | QXWZ_IDS_SAT_SYS_GLO | QXWZ_IDS_SAT_SYS_BDS | QXWZ_IDS_SAT_SYS_GAL
                              | QXWZ_IDS_SAT_SYS_QZS);
    // std::cout << "after assist_eph_request!! ret="<<ret<<std::endl;

    qxids_caps_info_t caps_info;
    rslt = sdk_hd_->get_caps_info(&caps_info);
    if (rslt == QXIDS_OK)
    {
      RCLCPP_INFO(get_logger(), "QX account caps info:");
      for (qxids_uint32_t i = 0; i < caps_info.caps_num; i++)
      {
        RCLCPP_INFO(get_logger(), "caps id: %04x\tcaps state: %d\texpire time: %lld\n", caps_info.caps[i].id,
                    caps_info.caps[i].state, caps_info.caps[i].expire_time);
      }
    }
    rslt = sdk_hd_->start();
    while ((rslt != QXIDS_OK) && (runing_ == true)) {
      RCLCPP_ERROR(get_logger(), "Fail to start location sdk rslt=%d!!!",rslt);
      sleep(2);
      rslt = sdk_hd_->start();
    }

    RCLCPP_INFO(get_logger(), "Success to start location sdk!!!");

    while (runing_)
    {
      sleep(1);
    };
    RCLCPP_INFO(get_logger(), "leave RunQxSdk");

    return false;
  }

  void HImuServiceNode::HandleQxFrame()
  {
    std::unique_ptr<SCIData> sci_data;
    QXGGATT qx_data;
    char buf[BUF_SIZE] = {0};
    memset((void*)&qx_data, 0, sizeof(qx_data));
    while (runing_) {
      while (!qx_frames_.empty()) {
        {
          std::lock_guard<std::mutex> lock(sci_mtx_);
          sci_data = std::move(qx_frames_.front());
          qx_frames_.pop();
        }
        memset(buf, 0, sizeof(buf));
        ChangeFrame(sci_data->data, buf);
        switch (sci_data->frm_type)
        {
        case QX_FRAME_TYPE_GGATT:
          HandleGgatt(buf, qx_data, sci_data->time);
          break;
        case QX_FRAME_TYPE_IMU:
          HandleHyImu(buf, qx_data, sci_data->time);
          break;
        default:
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    RCLCPP_INFO(get_logger(), "leave HandleQxFrame");
  }

  bool HImuServiceNode::IsValidQxFrameCheckSum(const char *_frm)
  {
    auto start = strchr(_frm, '$');
    auto end = strchr(_frm, '*');
    if ((start == nullptr) || (end == nullptr))
    {
      return false;
    }

    char calc_sum = 0;
    for (++start; start < end; start++)
    {
      calc_sum ^= *start;
    }

    char read_sum = strtol(end + 1, NULL, 16);
    if (read_sum != calc_sum)
    {
      PRT(DUMP_LOG_TYPE_PARABUF, "Fail to checksum : calc_sum=%d,read_sum=%d\r\n", calc_sum, read_sum);
    }
    return read_sum == calc_sum;
  }

  int HImuServiceNode::GetQxFrameType(const char *_buf)
  {
    int ret = -1;
    static char frm_names[QX_FRAME_TYPE_MAX][16] = {
        "$QXGGATT",
        "$HYIMU",
        "$GNRMC",
        "$GNGGA",
        "$QXMONVER"};

    if (strlen(_buf) < 5)
    {
      return ret;
    }

    int i = QX_FRAME_TYPE_GGATT;
    for (; i < QX_FRAME_TYPE_MAX; i++)
    {
      if (strstr(_buf, frm_names[i]) != nullptr)
      {
        ret = i;
        break;
      }
    }

    if (ret != -1)
    {
      switch (i)
      {
      case QX_FRAME_TYPE_GNGGA:
      {
        if (nullptr != strstr(_buf, "$GNGGA,,,"))
        {
          ret = -1;
        }
        break;
      }
      case QX_FRAME_TYPE_RMC : {
        if (nullptr != strstr(_buf, "$GNRMC,,V,,,,,,,,,")) {
          ret = -1;
        }
        break;
      }
      default:
        break;
      }
      if (ret != -1)
      {
        if (IsValidQxFrameCheckSum(_buf) == false)
        {
          ret = -1;
        }
      }
    }
    return ret;
  }

  void HImuServiceNode::ChangeFrame(const char *_src, char *_dst)
  {
    size_t j = 1;
    auto len = strlen(_src);
    _dst[0] = _src[0];
    for (size_t i = 1; i < len; i++, j++)
    {
      if (((_src[i] == ',') || (_src[i] == '*')) && (_src[i - 1] == ','))
      {
        _dst[j++] = '0';
      }
      _dst[j] = _src[i];
    }
  }

  double HImuServiceNode::ConvertToDecimalDegrees(double coordinate)
  {
    int coord_i = static_cast<int>(coordinate);
    int degree = coord_i / 100; // 获取前两位数作为度数
    // 提取分钟部分（后面的数值）
    double minutes = coordinate - (double)(degree * 100); // 获取分钟部分
    // 将分钟转换为度数，并与度数相加，得到十进制度
    double ret = (double)degree + (minutes / 60.0);
    return ret;
  }

  void HImuServiceNode::SetImuData(QXGGATT &_dt, uint64_t &_time_us)
  {
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = rclcpp::Time(_time_us / 1000000, (_time_us % 1000000) * 1000);
    imu_msg.header.frame_id = "Imu_qx";

    Eigen::Vector3d eulerAngle(_dt.Yaw * (M_PI / 180.0), _dt.Pitch * (M_PI / 180.0), _dt.Roll * (M_PI / 180.0));
    Eigen::AngleAxisd rollAngle(Eigen::AngleAxisd(eulerAngle(2), Eigen::Vector3d::UnitX()));
    Eigen::AngleAxisd pitchAngle(Eigen::AngleAxisd(eulerAngle(1), Eigen::Vector3d::UnitY()));
    Eigen::AngleAxisd yawAngle(Eigen::AngleAxisd(eulerAngle(0), Eigen::Vector3d::UnitZ()));

    Eigen::Quaterniond quaternion;
    quaternion = yawAngle * pitchAngle * rollAngle;
    imu_msg.orientation.x = quaternion.x();
    imu_msg.orientation.y = quaternion.y();
    imu_msg.orientation.z = quaternion.z();
    imu_msg.orientation.w = quaternion.w();
    // 设置角速度
    imu_msg.angular_velocity.x = _dt.AngX * (M_PI / 180.0); // rad/s
    imu_msg.angular_velocity.y = _dt.AngY * (M_PI / 180.0); // rad/s
    imu_msg.angular_velocity.z = _dt.AngZ * (M_PI / 180.0); // rad/s

    // 设置线性加速度
    imu_msg.linear_acceleration.x = _dt.AccX; // 米/秒2
    imu_msg.linear_acceleration.y = _dt.AccY; // 米/秒2
    imu_msg.linear_acceleration.z = _dt.AccZ; // 米/秒2
    imu_msg.orientation_covariance[0] = _dt.FS;

    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (queImu_.size() > 100) {
        RCLCPP_WARN(get_logger(), "should not happen, imu que exceed 100");
        queImu_.clear();
      }

      queImu_.push_back(imu_msg);
    } // added

    imu_pub_->publish(imu_msg);
  }

  bool HImuServiceNode::HandleGgatt(const char *_buf, QXGGATT &_dt, uint64_t &_time_us)
  {
    #define GGATT_DATA_NUM 35
    memset((void*)&_dt, 0, sizeof(_dt));
    uint32_t RTCMcount = 0;
    int cnt = sscanf(_buf,"$QXGGATT,%[^,],%lf,%c,%lf,%c,%u,%u," // numSv
      "%lf,%lf,%c,%lf,%c,%lf,%lf,"
      "%u,%lf,%lf,%lf,%Lf,%Lf,%Lf,"
      "%Lf,%Lf,%Lf,%Lf,%Lf,%Lf,%f,"
      "%f,%f,%f,%f,%f,%u,%6s",
      _dt.UTCtime,&_dt.Lat,&_dt.uLat,&_dt.Lon,&_dt.uLon, &_dt.FS, &_dt.numSv,
        &_dt.HDOP, &_dt.Msl, &_dt.uMsl, &_dt.Sep ,&_dt.uSep, &_dt.DiffAge, &_dt.DiffSta,
        &_dt.Flag, &_dt.Roll, &_dt.Pitch, &_dt.Yaw, &_dt.AccX, &_dt.AccY, &_dt.AccZ,
        &_dt.AngX, &_dt.AngY, &_dt.AngZ, &_dt.VE, &_dt.VU, &_dt.VN, &_dt.VERmc,
        &_dt.VNRmc, &_dt.VURmc, &_dt.LERmc, &_dt.LNRmc, &_dt.LURmc, &RTCMcount, _dt.Date);
    PRT(DUMP_LOG_TYPE_PARABUF,"=QXGGATT cnt=%d,time=%s,Lat=%lf,uLat=%c,Lon=%lf,uLon=%c,fs=%d,numSv=%u,\r\n",
      cnt,_dt.UTCtime, _dt.Lat, _dt.uLat, _dt.Lon, _dt.uLon,_dt.FS, _dt.numSv);
    PRT(DUMP_LOG_TYPE_PARABUF,"HDOP=%lf,Msl=%lf,uMsl=%c,Sep=%lf,uSep=%c,DiffAge=%lf,DiffSta=%lf\n",_dt.HDOP, _dt.Msl, _dt.uMsl, _dt.Sep,_dt.uSep, _dt.DiffAge, _dt.DiffSta);
    PRT(DUMP_LOG_TYPE_PARABUF,"Flag=%d,Roll=%lf,Pitch=%lf,Yaw=%lf,AccX=%LF,AccY=%LF,AccZ=%LF\r\n",_dt.Flag, _dt.Roll, _dt.Pitch, _dt.Yaw, _dt.AccX, _dt.AccY, _dt.AccZ);
    PRT(DUMP_LOG_TYPE_PARABUF,"AngX=%LF,AngY=%LF, AngZ=%LF,VE=%LF,VN=%LF, VU=%LF,VERmc=%f \r\n",_dt.AngX, _dt.AngY, _dt.AngZ, _dt.VE, _dt.VN, _dt.VU,_dt.VERmc);
    PRT(DUMP_LOG_TYPE_PARABUF,"VNRmc=%f, VURmc=%f,LERmc=%f, LNRmc=%f, LURmc=%f, RTCMcount=%d,utcdate=%s \r\n",_dt.VNRmc, _dt.VURmc, _dt.LERmc, _dt.LNRmc, _dt.LURmc,RTCMcount, _dt.Date);
    if (cnt != GGATT_DATA_NUM) {
      return false;
    }
    PRT(DUMP_LOG_TYPE_RCMCNT, "dt,%s,tm,%s,cnt=%d\r\n", _dt.Date, _dt.UTCtime, RTCMcount);

    uint64_t time_us(_time_us);
    if ((strlen(_dt.Date) >= 6) && (use_system_time_ == false))
    {
      time_us = QxTime2UTC_us(_dt) + GetGmtoOff() * 1000 * 1000;
    }

    static uint64_t gprv_time = 0;
    if (time_us - gprv_time < ggat_gap_) {
      return true;
    }
    gprv_time = time_us;
 
    sensor_msgs::msg::NavSatFix nav_msg;
    nav_msg.header.stamp = rclcpp::Time(time_us / 1000 / 1000, (time_us % 1000000) * 1000);
    nav_msg.header.frame_id = "gps_qx";
    nav_msg.status.status = 0;
    if (_dt.Flag == 1)
    {
      nav_msg.status.status = 1;
    }
    nav_msg.latitude = ConvertToDecimalDegrees(_dt.Lat);  // deg 度
    nav_msg.longitude = ConvertToDecimalDegrees(_dt.Lon); // deg 度
    nav_msg.altitude = _dt.Msl;
    nav_msg.position_covariance[0] = _dt.LERmc;
    nav_msg.position_covariance[1] = _dt.numSv;
    nav_msg.position_covariance[4] = _dt.LNRmc;
    nav_msg.position_covariance[8] = _dt.LURmc;
    nav_msg.position_covariance_type = _dt.FS;
    if (_dt.FS == 2)
    {
      nav_msg.position_covariance_type = 1;
    }
    else if (_dt.FS == 5)
    {
      nav_msg.position_covariance_type = 2;
    }
    else if (_dt.FS == 4)
    {
      nav_msg.position_covariance_type = 3;
    }
    nav_pub_->publish(nav_msg);
    PRT(DUMP_LOG_TYPE_TIME, "ggat,o,%ld,n,%ld\r\n", time_us, _time_us);
    return true;
  }

  bool HImuServiceNode::HandleHyImu(const char *_buf, QXGGATT &_dt, uint64_t &_time_us)
  {
#define HIMU_DATA_CNT 9
    double time_d = 0;
    double speed = 1;
    ChangeImuState2DV(true);
    int cnt = sscanf(_buf, "$HYIMU,%lf,%Lf,%LF,%LF,%LF,%LF,%LF,%lf,%u",&time_d,
      &_dt.AccX,&_dt.AccY,&_dt.AccZ,&_dt.AngX,&_dt.AngY, &_dt.AngZ, &speed, &_dt.FS);

    PRT(DUMP_LOG_TYPE_PARABUF,"=HYIMU cnt=%d,time_d=%lf,AccX=%Lf,aacy=%Lf,aacz=%LF,AngX=%LF,AngY=%LF,AngZ=%LF,speed=%LF,his=%u \r\n",
      cnt,time_d, _dt.AccX, _dt.AccY, _dt. AccZ, _dt.AngX, _dt.AngY, _dt.AngZ, speed, _dt.FS);
    if ((HIMU_DATA_CNT != cnt) || (time_d < 10)) {
      return false;
    }
    auto time_us = (time_d * 1000);
    static auto prv_time = time_us;
    if ((time_us - prv_time) > ABNORMAL_TIME_INTERVAL_US) {
      RCLCPP_ERROR(get_logger(), "=hyimu,error time n=%lf,p=%lf",time_us, prv_time);
      PRT(DUMP_LOG_TYPE_PARABUF,"=hyimu,error time n=%lf,p=%lf\r\n",time_us, prv_time);
      prv_time = time_us;
      return false;
    }
    if (prv_time > time_us) {
      sys_imu_base_ = 0;
      qx_imu_base_ = 0;
      PRT(DUMP_LOG_TYPE_ALL,"Change p>n: imu prv =%lf, now=%lf,now=%lld \r\n",prv_time, time_us,_time_us);
    }
    prv_time = time_us;
    auto t_us = _time_us;
    if (0 == qx_utc_base_)
    {
      if (sys_imu_base_ < 1)
      {
        sys_imu_base_ = time_us;
        sys_utc_base_ = _time_us;
      }else if ((time_us - sys_imu_base_) > (_time_us - sys_utc_base_)) {
        PRT(DUMP_LOG_TYPE_ALL,"Change diff>n: imu nowi=%lf,nowu=%lld,prvi=%lf,prvu=%lld \r\n",time_us, _time_us,sys_imu_base_,sys_utc_base_);
        sys_imu_base_ = time_us;
        sys_utc_base_ = _time_us;
      }
      t_us = (uint64_t)(time_us - sys_imu_base_) + sys_utc_base_;
    }
    else
    {
      if (qx_imu_base_ < 1)
      {
        qx_imu_base_ = time_us;
      }else if ((time_us - qx_imu_base_) > (_time_us - qx_utc_base_)) {
        PRT(DUMP_LOG_TYPE_ALL,"Change diff>n: qimu nowi=%lf,nowu=%lld,prvqi=%lf,prvqu=%lld \r\n",time_us, _time_us,qx_imu_base_,qx_utc_base_);
        qx_imu_base_ = time_us;
      } 
      t_us = (uint64_t)(time_us - qx_imu_base_) + qx_utc_base_;
    }

    PRT(DUMP_LOG_TYPE_TIME, "imu,%ld,o,%lf,n,%ld\r\n", t_us, time_us, _time_us);
    SetImuData(_dt, t_us);
    return true;
  }

  void HImuServiceNode::FuseImuAndWheel()
  { // added function
    RCLCPP_INFO(get_logger(), "Enter FuseImuAndWheel !");
    while (runing_)
    {
      ImuDataPtr imu_data_ptr = nullptr;
      WheelDataPtr wheel_data_ptr = nullptr;

      if (!queImu_.empty()) {
        imu_mutex_.lock();
        sensor_msgs::msg::Imu imu_msg = std::move(queImu_.front());
        queImu_.pop_front();

        imu_data_ptr = std::make_shared<IMUData>();
        imu_data_ptr->timestamp = get_time_sec(imu_msg.header.stamp);

        // RCLCPP_INFO(get_logger(), "Imu ts : %lf!", imu_data_ptr->timestamp);
        if (queImu_.size() > 10) {
          RCLCPP_WARN(get_logger(), "why !!! imu ts: %lf, imu size: %ld, wheel size: %ld, qx_frames size: %ld",
                            imu_data_ptr->timestamp, queImu_.size(), queWheel_.size(), qx_frames_.size());
        }

        imu_mutex_.unlock();
        imu_data_ptr->angle_velocity << imu_msg.angular_velocity.x,
            imu_msg.angular_velocity.y,
            imu_msg.angular_velocity.z;
        imu_data_ptr->linear_accel << imu_msg.linear_acceleration.x,
            imu_msg.linear_acceleration.y,
            imu_msg.linear_acceleration.z;
        curr_imu_ptr_ = imu_data_ptr;
        if (!eskf_ptr_->IsInitialized() && curr_wheel_ptr_ != nullptr) {
            if (eskf_ptr_->Init(*curr_wheel_ptr_, *curr_imu_ptr_)) {
                RCLCPP_INFO(get_logger(), "Imu Wheel Initialized !");
            }
        }

        if (eskf_ptr_->IsInitialized()) {
          // if (imu_data_ptr->timestamp < curr_wheel_ptr_->timestamp) {
          eskf_ptr_->Predict(*curr_imu_ptr_);
          // }
        }
      }

      if (!queWheel_.empty())
      {
        DataBean data_bean = queWheel_.front();
        queWheel_.pop_front();

        if (curr_imu_ptr_ == nullptr) {
          RCLCPP_ERROR(get_logger(), "not any imu received, cur wheel ts: %lf", data_bean.ts);
          continue;
        }

        wheel_data_ptr = std::make_shared<WHEELData>();
        wheel_data_ptr->timestamp = data_bean.ts; // Use IMU timestamp for alignment
        uint8_t gear = data_bean.gear_status;
        if (curr_wheel_ptr_ != nullptr) {
          double test_dt = wheel_data_ptr->timestamp - curr_wheel_ptr_->timestamp;
          if (test_dt > 0.1 || test_dt < -0.001) {
            RCLCPP_ERROR(get_logger(), "can wheel delay: %lf, cur_ts: %lf, last_ts: %lf", test_dt, wheel_data_ptr->timestamp, curr_wheel_ptr_->timestamp);
          }
        }

        wheel_data_ptr->left_rpm = gear == 2 ? -data_bean.left_wheel_speed : data_bean.left_wheel_speed;
        wheel_data_ptr->right_rpm = gear == 2 ? -data_bean.right_wheel_speed : data_bean.right_wheel_speed;
        wheel_data_ptr->y_spd = -data_bean.y_spd;
        wheel_data_ptr->gear = gear;
        // wheel_data_ptr->rad_wheel = data_bean.
        // RCLCPP_INFO(get_logger(), "ts: %lf, gear: %d left speed: %f, right speed: %f, y_spd: %f",
        // wheel_data_ptr->timestamp, gear, wheel_data_ptr->left_rpm, wheel_data_ptr->right_rpm, wheel_data_ptr->y_spd);
        wheel_data_ptr->cov(0, 0) = 0.04;                  // 0.04 m/s2
        wheel_data_ptr->cov(1, 1) = 0.01;                  // 0.01 m/s
        wheel_data_ptr->cov(2, 2) = 0.01;                  // 0.01 m/s
        curr_wheel_ptr_ = wheel_data_ptr;

        // if (wheel_data_ptr->timestamp < curr_imu_ptr_->timestamp) {
        if (eskf_ptr_->CorrectWheel(*curr_wheel_ptr_)) {
          nav_msgs::msg::Odometry pose_odometry;
          pose_odometry.header.stamp = get_ros_time(wheel_data_ptr->timestamp);
          pose_odometry.header.frame_id = "Odom";
          Eigen::Matrix4d imu_pose = eskf_ptr_->GetPose();
          Eigen::Matrix3d R = imu_pose.block<3, 3>(0, 0);
          Eigen::Vector3d euler = Rotation2EulerAngles(R);

          Eigen::Vector3d dl = eskf_ptr_->GetEigDl();
          wheel_posi_.x() += dl.x();
          wheel_posi_.y() += dl.y();
          if (fabs(euler(1)) > kDegree2Radian)
          {
            wheel_posi_.z() += dl.z();
          }

          // wheel_posi_.x() += eskf_ptr_->GetDl() * std::cos(euler(0));
          // wheel_posi_.y() += eskf_ptr_->GetDl() * std::sin(euler(0));
          // if (fabs(euler(1)) > kDegree2Radian)
          // {
          //   wheel_posi_.z() += eskf_ptr_->GetDl() * std::sin(-euler(1));
          // }
          imu_pose.block<3, 1>(0, 3) = wheel_posi_;
          Eigen::Matrix4d body_pose = extrinT_Imu2Body_ * imu_pose * extrinT_Body2Imu_;
          Eigen::Quaterniond quat_eig(R);
          geometry_msgs::msg::Quaternion quat_msg = tf2::toMsg(quat_eig);
          pose_odometry.pose.pose.position.x = body_pose(0, 3);
          pose_odometry.pose.pose.position.y = body_pose(1, 3);
          pose_odometry.pose.pose.position.z = body_pose(2, 3);
          pose_odometry.pose.pose.orientation = quat_msg;
          //velocity
          // double spd = eskf_ptr_->GetSpeed();
          // Eigen::Vector3d vel = R * Eigen::Vector3d(spd, 0.0, 0.0);
          Eigen::Vector3d vel = eskf_ptr_->GetVeluse();
          pose_odometry.twist.twist.linear.x = vel.x();
          pose_odometry.twist.twist.linear.y = vel.y();
          pose_odometry.twist.twist.linear.z = vel.z();
          // pose_odometry.twist.covariance[0] = spd;
          pose_odometry.twist.covariance[0] = wheel_data_ptr->left_rpm;
          pose_odometry.twist.covariance[1] = wheel_data_ptr->right_rpm;
          pose_odometry.twist.covariance[2] = wheel_data_ptr->gear;
          
          odom_pub_->publish(pose_odometry);
        }
      }

      if (imu_data_ptr == nullptr && wheel_data_ptr == nullptr) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
    }
  }

  bool HImuServiceNode::HandleRmc(char *_buf, QXGGATT &_dt, uint64_t &_now_us)
  {
    static uint32_t count = 0;
    static bool need_to_sync_time = true;
    if (need_to_sync_time == false) {
      return true;
    }
    if (count < 2) {
      count++;
      return true;
    }
    char buf[128] = {0};
    memset(buf, 0, sizeof(buf));
    ChangeFrame(_buf, buf);

    double spd = 0, cog = 0;
    char status = 0;
    auto cnt = sscanf(buf, "$GNRMC,%[^,],%c,%lf,%1s,%lf,%1s,%lf,%lf,%[^,]",
      _dt.UTCtime, &status, &_dt.Lat, &_dt.uLat,&_dt.Lon,&_dt.uLon, &spd, &cog, _dt.Date);
    if ((cnt != 9) || (strlen(_dt.UTCtime) == 0) || (strlen(_dt.Date) == 0)) {
      PRT(DUMP_LOG_TYPE_PARABUF,"  cnt=%d,UTCtime=%s,Flag=%c,Lat=%lf,uLat=%c,Lon=%lf,uLon=%c,spd=%lf,cog=%lf,Date=%s\r\n",
        cnt,_dt.UTCtime, status,_dt.Lat,_dt.uLat,_dt.Lon,_dt.uLon, spd, cog, _dt.Date);
    } else {
#define MAX_TRAN_COST (1000*1000)
      if ((0 == qx_utc_base_) && ((GetTickCount() - init_time_) > tell_time_timeout_)) {
        RCLCPP_INFO(get_logger(), "exceed %ld seconds, not read gps time,so use system time", tell_time_timeout_);
        PRT(DUMP_LOG_TYPE_ALL,"exceed %ld seconds, not read gps time,so use system time\r\n", tell_time_timeout_);
        use_system_time_ = true;
        need_to_sync_time = false;
        return true;
      }
      auto utc_time = QxTime2UTC_us(_dt);
      int64_t crt_diff = _now_us - utc_time;
      if (utc_time > SYS_MIN_UTC_US) //2023-01-1 --- 2032-1-1
      {
        static int64_t qx_sys_diff = MAX_TRAN_COST;
        utc_time = utc_time + (GetGmtoOff() * 1000 * 1000);
        if ((0 == qx_utc_base_) || (_now_us < utc_time) || ((_now_us > utc_time) && (qx_sys_diff > crt_diff))) {
          utc_time = utc_time + SERIAL_TXRX_MIN_TIME_US;
          struct timeval sync_time;
          sync_time.tv_sec = utc_time / (1000 * 1000);
          sync_time.tv_usec = (utc_time % (1000 * 1000));
          if (settimeofday(&sync_time, NULL) == 0)
          {
            if ((qx_sys_diff > crt_diff) && (crt_diff > 0)) {
              qx_sys_diff = crt_diff;
            } else if (0 == qx_utc_base_) {
              qx_sys_diff = (20 * SERIAL_TXRX_MIN_TIME_US);
            } else if (_now_us < utc_time) {
              qx_sys_diff = SERIAL_TXRX_MIN_TIME_US;
              if ((utc_time - _now_us) < SERIAL_TXRX_MIN_TIME_US) {
                need_to_sync_time = true;
              }
            }
            qx_utc_base_ = utc_time;
            qx_imu_base_ = 0.0;
            sys_imu_base_ = 0;
            PRT(DUMP_LOG_TYPE_ALL,"Success to set datetime [%ld],now=%ld,utc=%lld\r\n",utc_time, _now_us,qx_utc_base_);
            RCLCPP_INFO(get_logger(), "Success to set datetime [%ld],now=%ld !!!",utc_time, _now_us);
            static uint32_t success_sync_time = 0;
            success_sync_time++;
            if ((success_sync_time < UTC_SYNC_MAX_COUNT) && ((GetTickCount() - init_time_) <= tell_time_timeout_)) {
              need_to_sync_time = true;
            }
          }
          else
          {
            PRT(DUMP_LOG_TYPE_ALL,"Fail to set datetime [%lld],now=%lld,rt=%s \r\n",utc_time, _now_us,_dt.UTCtime);
            RCLCPP_INFO(get_logger(), "Fail to set datetime error = %d!!!", errno);
          }
        } else if ((crt_diff > 0) && ( crt_diff < SERIAL_TXRX_MIN_TIME_US)) {
          PRT(DUMP_LOG_TYPE_ALL,"Not need to change datetime [%ld],now=%ld\r\n",utc_time, _now_us);
          need_to_sync_time = true;
          return true;
        }
      } 
    }
    return true;
  }

  /////////////////////////////////////////////////////
  qxids_int32_t HImuServiceNode::open_serial_dev(const qxids_char_t *serial_dev)
  {
    qxids_int32_t ret = -1;
    RCLCPP_INFO(get_logger(), "opening device : %s", serial_dev);
    /* O_RDWR Read/Write access to serial port           */
    /* O_NOCTTY - No terminal will control the process   */
    /* O_NDELAY -Non Blocking Mode,Does not care about-  */
    /* -the status of DCD line,Open() returns immediatly */
    auto ser_fd = open(serial_dev, O_RDWR | O_NONBLOCK | O_NOCTTY);  // open serial

    struct serial_struct ser_data;
    ret = ioctl(ser_fd, TIOCGSERIAL, &ser_data);
    ser_data.xmit_fifo_size = 32*1024; //32k
    ret = ioctl(ser_fd, TIOCSSERIAL, &ser_data);
    if ((ser_fd > 0) && (SetSerialAttr(ser_fd) == 0)) {
      RCLCPP_INFO(get_logger(),"Success to open ver1serial !!!");
      rx_fd_.store(ser_fd);
      ret = 0;
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "Fail to open serial,fd=%d,error=%d !!!", ser_fd, errno);
    }
    return ret;
  }

  void HImuServiceNode::ChangeImuState2DV(bool _valid)
  {
    static int64_t priv_tm = 0;
    static bool prv_state = true;
    auto now_t = now_us();
    if (prv_state == _valid) {
      priv_tm = now_t;
      return;
    }
    if ((!_valid) && ((now_t - priv_tm) < DV_IMU_STATE_TIMEOUT_NS)) {
      return;
    }
    std::lock_guard<std::mutex> lock(dv_mtx_);
    std::ofstream dv_of(DV_IMU_STATE_FILEPATH);
    if (dv_of.is_open()) {
      priv_tm = now_t;
      prv_state = _valid;
      dv_of << prv_state ? 1 : 0;
      dv_of.close();
    }
  }

  int HImuServiceNode::SetSerialAttr(int fd)
  {
    struct termios newtio = { 0 };
    newtio.c_cflag = CLOCAL | CREAD;
    newtio.c_cflag &= ~CSIZE;
    newtio.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR); // for linux

    newtio.c_cflag |= CS8;
    newtio.c_cflag &= ~PARENB;

    cfsetispeed(&newtio, B460800);
    cfsetospeed(&newtio, B460800);

    newtio.c_cflag &= ~CSTOPB;
    newtio.c_cc[VTIME] = 1;
    // newtio.c_cc[VMIN]  = 1;
    newtio.c_cc[VMIN]  = 0;

    newtio.c_lflag &= ~(ECHO | ECHONL | ICANON | IEXTEN | ISIG); // for linux
    newtio.c_oflag &= ~OPOST;                                    /*No Output Processing*/

    tcflush(fd, TCIOFLUSH);
    if ((tcsetattr(fd, TCSANOW, &newtio)) != 0)
    {
      std::cout << "Fail to set serial erro: " << errno << std::endl;
      RCLCPP_WARN(get_logger(), "Fail to set serial erro: %d\r\n",errno);
      return -1;
    }
    return 0;
  }

  void HImuServiceNode::transmit_wheel_speed_data()
  {
    auto ins = GetInstance();

    DataBean data_bean_ = data_can_->get_can_data();
    if (queWheel_.size() > 100) {
      RCLCPP_WARN(get_logger(), "should not happen, wheel que exceed 100");
      queWheel_.clear();
    }

    queWheel_.push_back(data_bean_);

    SendQXdataStr buf = data_can_->get_data();
    if (ins->rx_fd_.load() > 0)
    {
      send_cmd2mc(ins->rx_fd_.load(), (qxids_char_t *)&buf, sizeof(buf));
      PRT(DUMP_LOG_TYPE_INJECT,"i,wheel,n,%ld,v,%d,T,%d\r\n",now_us(), buf.VehSpdAvg, buf.TrShftLvrPos);
    }
    ins->ChangeImuState2DV(false);
    auto now = now_us();
    if ((prv_read_tm_ > 0) && (now - prv_read_tm_ > 1000000)) {
      RCLCPP_WARN(ins->get_logger(), "Warning: read serial time out!!!");
      prv_read_tm_ = now;
    }
  }

  qxids_int32_t HImuServiceNode::ReadSerialData()
  {
    // pthread_t this_thread = pthread_self();
    // // 获取当前线程的调度参数
    // sched_param sch_params;
    // int policy;
    // pthread_getschedparam(this_thread, &policy, &sch_params);
    // // 设置优先级为最高优先级
    // sch_params.sched_priority = sched_get_priority_max(SCHED_RR) -1;
    // if (pthread_setschedparam(this_thread, SCHED_RR , &sch_params)) {
    //     std::cerr << "Failed to set thread scheduling: " << strerror(errno) << std::endl;
    // } else {
    //     std::cout << "Thread priority set to maximum." << std::endl;
    // }
#if IS_DEBUG
    RCLCPP_INFO(get_logger(), "read data debug OK");
    qxids_char_t dts[10][256] = {
        "$GNRMC,042453.400,A,2309.018190,N,11330.256345,E,2.508,1.55,030325,,E,D,V*79",
        "$QXGGATT,042453.300,2309.017734,N,11330.256498,E,4,33,0.71,14.477,M,-6.189,M,6.0,3979,1,-0.244,-0.256,1.245,0.708,-0.624,-9.791,-0.063,-1.831,0.226,0.037,1.274,-0.000,0.039,0.029,0.030,0.089,0.065,0.157,80,030325*42\n\r",
        " $QXGGATT,042453.400,2309.017803,N,11330.256499,E,4,33,0.71,14.477,M,-6.189,M,6.1,3979,1,-0.318,-0.352,1.367,0.057,0.098,-10.020,-1.068,-0.860,1.299,0.034,1.290,0.003,0.039,0.029,0.030,0.089,0.065,0.157,80,030325*7B\r\n",
        ",, $HYIMU,756813.06,0.383,-0.177,9.821,0.718,-1.982,-1.295,4.6*6F",
        ",5, $QXGGATT,042453.430,2309.017824,N,11330.256499,E,4,32,0.72,14.477,M,-6.189,M,6.1,3979,1,-0.355,-0.364,1.391,0.363,0.576,-9.116,-1.723,-0.733,0.963,0.044,1.293,-0.001,0.039,0.029,0.030,0.089,0.065,0.157,80,030325*62\n\r",
        "$QXGGATT,042453.480,2309.017859,N,11330.256499,E,4,32,0.72,14.477,M,-6.189,M,6.1,3979,1,-0.391,-0.386,1.434,-0.397,0.447,-9.978,-0.126,-0.351,0.784,0.043,1.289,0.001,0.039,0.029,0.030,0.089,0.065,0.157,80,030325*6E\r\n",
        "$HYIMU,756822.09,-0.109,-0.246,10.036,0.753,-1.798,-0.919,0.0*7E,$HYIMU,756831.11,-0.694,-0.832,10.204,0.753,",
        ",-2.109,-0.866,0.0*78\r\n",
        ",, $QXGGATT,055036.900,3117.840092,N,12131.005089,E,1,24,0.79,-0.174,M,11.141,M,,,0,,,,,,,,,,0.014,-0.012,-0.027,0.624,0.417,0.495,5.736,3.008,12.810,131,140225*64",
        ",$TEResetInfo,5,43,2,0,$GNRMC,051238.000,A,3117.857385,N,12131.022739,E,0.001,,240125,,E,A,V*60,"};
    int cnt = 0;
    while (runing_)
    {
      qxids_char_t *str = dts[cnt % 10];
      HandleData(str, strlen(str), nullptr);
      std::this_thread::sleep_for(std::chrono::milliseconds(5000));
      cnt++;
    }
    RCLCPP_INFO(get_logger(), "read data debug over");
    return 0;
#endif
    
    fd_set input;
    qxids_int32_t max_fd = rx_fd_.load() + 1;
    qxids_int32_t n;
    qxids_char_t data[BUF_SIZE];
    struct timeval tv;
    tv.tv_sec = SERIAL_TIME_OUT_MS / 1000;
    tv.tv_usec = (SERIAL_TIME_OUT_MS % 1000) * 1000;
    uint32_t timeount_cnt = 0;
    uint64_t prv_read_tm_us = now_us();

    while (runing_)
    {
      /* Initialize the input set */
      FD_ZERO(&input);
      FD_SET(rx_fd_.load(), &input);
      tv.tv_sec = SERIAL_TIME_OUT_MS / 1000;
      tv.tv_usec = (SERIAL_TIME_OUT_MS % 1000) * 1000;
      n = select(max_fd, &input, NULL, NULL, &tv);

      /* See if there was an error */
      if (n > 0) {
        /* We have input */
        if (FD_ISSET(rx_fd_.load(), &input)) {
          auto len = read(rx_fd_.load(), data, sizeof(data));
          if (len > 0) {
            HandleData(data, (size_t)len,sdk_hd_);
            memset(data, 0, sizeof(data));
            auto now_t = now_us();
            if (now_t - prv_read_tm_us > 10 * 1000 * 1000) {
              RCLCPP_INFO(get_logger(), "continu to read data from serial!");
              prv_read_tm_us = now_t;
            }
          }
          timeount_cnt = 0;
        } else {
          timeount_cnt++;
          if (timeount_cnt > SERIAL_READ_TIMECOUT_MAX_CNT) {
            RCLCPP_WARN(get_logger(), "Warning : read other fd,now=%ld, fd=%d!!!",now_us(),rx_fd_.load());
            timeount_cnt = 0;
          }
        }
      } else if (n < 0) {
        PRT(DUMP_LOG_TYPE_ALL,"Faild to read serial to exit,now=%ld, reason=%d\r\n",now_us(),n);
        RCLCPP_ERROR(get_logger(), "Fail to select serial exit,now=%ld, reason=%d!!!",now_us(),n);
        break;
      } else {
        timeount_cnt++;
        if (timeount_cnt > SERIAL_READ_TIMECOUT_MAX_CNT) {
          RCLCPP_WARN(get_logger(), "Warning : read serail timeout,now=%ld, fd=%d!!!",now_us(),rx_fd_.load());
          timeount_cnt = 0;
        }
      }
    }
    RCLCPP_INFO(get_logger(), "leave ReadSerialData");
    return 0;
  }

  qxids_int32_t HImuServiceNode::send_cmd2mc(qxids_int32_t fd, qxids_char_t const *cmd, qxids_int32_t len)
  {
    if (fd < 1 || cmd == nullptr || len <= 0) return 0;
    qxids_int32_t offset = 0;
    std::lock_guard<std::mutex> lock(serial_mtx_);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (offset < len && std::chrono::steady_clock::now() < deadline) {
      const auto count = write(fd, cmd + offset, len - offset);
      if (count > 0) offset += count;
      else if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) break;
      else usleep(100);
    }
    if (offset != len) RCLCPP_WARN(get_logger(), "串口写入不完整：%d/%d 字节", offset, len);
    return offset;
  }

  void HImuServiceNode::HandleExternalRtcm(std_msgs::msg::UInt8MultiArray::ConstSharedPtr message)
  {
    if (!hasco_external_ntrip_) return;
    const auto &data = message->data;
    if (!hasco_valid_rtcm(data.data(), data.size())) {
      ++hasco_rtcm_errors_;
    } else {
      const auto written = send_cmd2mc(rx_fd_.load(), reinterpret_cast<const char *>(data.data()), data.size());
      hasco_rtcm_bytes_ += written;
      if (static_cast<size_t>(written) == data.size()) ++hasco_rtcm_frames_;
      else ++hasco_rtcm_errors_;
    }
    std::ostringstream value;
    value << "{\"bytes_written\":" << hasco_rtcm_bytes_
          << ",\"frames_written\":" << hasco_rtcm_frames_
          << ",\"errors\":" << hasco_rtcm_errors_ << "}";
    std_msgs::msg::String status;
    status.data = value.str();
    hasco_rtcm_status_pub_->publish(status);
  }

  qxids_void_t HImuServiceNode::cb_status_response(qxids_int32_t status)
  {
    auto ins = GetInstance();
    RCLCPP_INFO(ins->get_logger(), "status: : %d ", status);
    if (status == QXIDS_STATUS_CAP_START_SUCCESS)
    {
      ins->cap_start_succ_ = 1;
    }
    else if (status == QXIDS_STATUS_AUTH_SUCCESS)
    {
      ins->g_acc_auth_succ_ = 1;
      RCLCPP_INFO(ins->get_logger(), "Success to authentication !!!");
    }
  }

  qxids_void_t HImuServiceNode::cb_fill_rtcm_data(qxids_char_t const *buf, qxids_size_t len)
  {
    auto ins = GetInstance();
    if ((buf != NULL) && (ins->rx_fd_.load() > 0))
    {
      PRT(DUMP_LOG_TYPE_INJECT, "rtcm,n,%ld,len,%d\r\n", now_us(), len);
      assert((qxids_uint8_t)buf[0] == 0xD3);
      assert((qxids_uint8_t)(buf[1] & 0xfc) == 0x00);
      ins->send_cmd2mc(ins->rx_fd_.load(), buf, len);

      // if(rtcm_fd == NULL) {
      //   char filename[512] = {0};
      //   snprintf(filename, sizeof(filename), "%s/rtcm_dump_%d.bin",g_debug_dump_path.c_str(), getpid());
      //   rtcm_fd = fopen(filename, "wb");
      //   if (rtcm_fd == NULL) {
      //     std::cout << "Error : to open file :"<< filename << "error="<< errno << std::endl;
      //     return;
      //   }
      // }
      // auto ret = fwrite(buf, sizeof(qxids_char_t), len, rtcm_fd);
      // if (ret != len) {
      //   PRT(DUMP_LOG_TYPE_INJECT,"write rtcm error %d!",ret);
      // }
    }
  }

  qxids_void_t HImuServiceNode::cb_fill_agnss_data(qxids_char_t const *buf, qxids_size_t len)
  {
    auto ins = GetInstance();
    PRT(DUMP_LOG_TYPE_INJECT, "agnss,n,%ld,len,%d\r\n", now_us(), len);
    if (ins->rx_fd_.load() > 0) {
      ins->send_cmd2mc(ins->rx_fd_.load(), buf, len);
    }
  }

  qxids_void_t HImuServiceNode::cb_fill_nmea_info(qxids_uint64_t timep, const qxids_char_t *nmea, qxids_size_t len)
  {
    static uint16_t cnt = 0;
    cnt++;
    auto ins = GetInstance();
    RCLCPP_DEBUG(ins->get_logger(), "nmea count : %d ,timep:%lld", cnt, timep);
    qxids_char_t buf[512] = {0};
    if (nmea)
    {
      snprintf(buf, len - 2, "%s", nmea);
    }
    else
    {
      RCLCPP_INFO(ins->get_logger(), "nmea pointer NULL");
    }
  }

  void HImuServiceNode::StopQxSdk()
  {
    if (sdk_hd_ != nullptr) {
      sdk_hd_->stop();
      sdk_hd_->cleanup();
      sdk_hd_ = nullptr;
    }

    // if (rtcm_fd != NULL) {
    //   fclose(rtcm_fd);
    //   rtcm_fd = NULL;
    // }
    if (g_dump_file != NULL) {
      fflush(g_dump_file);
      fclose(g_dump_file);
      g_dump_file = NULL;
    }
    if (hasco_external_ntrip_) {
      RCLCPP_INFO(get_logger(), "外部差分接口已清理（本模式未启动千寻 SDK）");
    } else {
      RCLCPP_INFO(get_logger(), "千寻 SDK 清理完成");
    }
  }

} // namespace himu

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(himu::HImuServiceNode)