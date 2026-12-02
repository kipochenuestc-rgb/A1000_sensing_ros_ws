
#include <chrono>
#include <iostream>
#include <string>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <thread>
#include <fstream>
#include <sstream>
#include <vector>
#include <csignal>
#include <mutex>
#include <atomic>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include "SafeQueue.h"
#include "xtool.hpp"
#include "Bus/CanFdBus.hpp"
#include "Frame/CanFdFrame.hpp"
#include "Bus/CanBus.hpp"
#include "Frame/CanFrame.hpp"
#include "Dbc.h"
#include "DbcBuilder.h"
#include "DbcMessage.h"
#include "xtool.hpp"
#include <iostream>
#include "imu_type.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "radar_type.hpp"
#include "UDPInterface.hpp"
#include "vehicle_type.h"

#define CHASSIS_BUF_LEN 16
#define RPM_2_SPEED(drive_wheel_rpm, wheel_radius) (std::abs(static_cast<float>(drive_wheel_rpm) / 60.0 * 2 * 3.1415926 * wheel_radius))  // m/s::fabs(static_cast<float>(drive_wheel_rpm) / 60.0 * 2 * 3.1415926 * 0.165))  // m/s    cr3车轮半径 0.165
#define RPM_DIA_DEC_2_SPD(drive_wheel_rpm, diameter,motor_dec_ratio) (static_cast<float>(drive_wheel_rpm) / 60.0 * 3.1415926 * (diameter) / motor_dec_ratio) // m/s

/// DR5
#define calc_f_spd_m_s(f_vcu_spd_val) (f_vcu_spd_val * 0.0023603 ) // m/s
#define calc_b_spd_m_s(f_vcu_spd_val) (f_vcu_spd_val * 0.002384729 ) // m/s

using namespace std;
using namespace udp;
using namespace std::chrono;

struct DataBean
{
    double  ts ;               // 秒 
    float   x_spd           ;  // m/s
    float   y_spd           ;  // m/s 
    float   steer_angle     ;  // 车轮弧度
    float   wheel_diameter  ;  // 车轮直径
    uint8_t gear_status    ;   // 协议档位  0:未知 1:P档 2:R档 3:N档 4:D档
    uint8_t drive_mode    ;    // 1：单阿克曼 2：双阿克曼 3: 蟹行
    
    float   left_wheel_speed  = 0.0;  // m/s
    float   right_wheel_speed = 0.0;  // m/s

    // float fl_speed ;
    // float fr_speed ;
    // float rl_speed ;
    // float rr_speed ;
    // int32_t left_wheel_pulse  = 0;    //
    // int32_t right_wheel_pulse = 0;    //
    // float fl_steer_angle = 0;  // rad
    // float fr_steer_angle = 0;  // rad
    // float rl_steer_angle = 0;  // rad
    // float rr_steer_angle = 0;  // rad
} ;
//__attribute__((packed, aligned(1))) InfoForLocation;


class CanDataReader
{
public:
    CanDataReader();
    ~CanDataReader();
    void Stop();
    void start(const std::shared_ptr<rclcpp::Node> &node);
    SendQXdataStr get_data();
    // const DataBean&  get_can_data();
    DataBean get_can_data();   //added

private:
    const std::string CR3_Chassis_Type     = "CR3" ;
    const std::string DR3_Chassis_Type     = "DR3" ;
    const std::string DR5_Chassis_Type     = "DR5" ;
    const std::string DR5_V_Chassis_Type   = "DR5_V" ;
    const std::string CR3_MCU_Chassis_Type = "CR3_MCU" ;
    const std::string YC4_MCU_Chassis_Type = "YC4_MCU" ;

    /// DR3 
    const unsigned long DR3_chassisMotionInfo_ci = 0x10b01b2;
    const unsigned long DR3_GearInfo_ci          = 0x10b01c9;
    const unsigned long DR3_DriveMotionInfo_ci   = 0x10b01b7;

    /// DR5V and CR3 
    const unsigned long DR5V_chassisMotionInfo_ci            = 0x10b01b2;
    const unsigned long DR5V_GearInfo_ci                     = 0x10b01c6;
    const unsigned long DR5V_DriveMotionInfo_ci              = 0x10b01b7;
    const unsigned long DR5V_VehicleParamInfo_ci             = 0x10b01c0;
    const unsigned long DR5V_SteerInnerAngleInfo_010B01C5_ci = 0x10b01c5;

    /// DR5 
    const unsigned long Real_VehicleStatus_0x502_ic = 0x502;
    const unsigned long RX_ActualMotoSpd_0x505_ic   = 0x505;
    rclcpp::Logger logger_ = rclcpp::get_logger("ws_service");

    std::shared_ptr<DataBean> data_bean_;
    std::atomic<bool> running_ = false ;
    std::once_flag hasco_stop_once_; 
    string chassis_type_ = "CR3";
    string can_interface = "";
    string dbc_file_path = "";
    float wheel_radius = 0.165;
    float mWheelDiameterM = 0.33;  //m 
    float mMotorDecRatio = 1;  
    bool hasRecvDiameterSignal = false; 
    NewEagle::Dbc dbc;
    mutable std::mutex data_mutex_;

    std::queue<DataBean> queueWheel; //added

    std::unique_ptr<CanBus> can_driver_;
    std::unique_ptr<std::thread> can_recv_thread;
    void receiveCanData();
    void DR3processMessage(BaseCanFrame *frameMsg);
    void DR5processMessage(BaseCanFrame *frameMsg);
    void DR5VprocessMessage(BaseCanFrame *frameMsg);
    uint8_t ConvertGearStatus(const uint8_t gear);
    void connect_can();
    bool init_dbc(string dbc_file_path);
    uint8_t calculateCRC(const uint8_t *data, size_t length);
    std::shared_ptr<rclcpp::Node> node_;

    /// mcu
    string send_ip = "192.168.225.100";
    string recv_ip = "192.168.225.2";
    int port = 9092;
    bool is_print_log = false;
    InfoForLocation info_for_loc_msg;
    std::unique_ptr<SocketUDP> udpSocket_;
    void InitSocketUDP();
    void RecvMcuData();
};
