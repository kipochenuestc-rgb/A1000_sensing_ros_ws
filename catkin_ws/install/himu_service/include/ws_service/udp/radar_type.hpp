#ifndef radar_type_HPP
#define radar_type_HPP

#include <cstdint>
#include <vector>
#include <string>
#include <linux/can.h>
#include <linux/can/raw.h>

using namespace std;

struct CanBuffer
{
  can_frame CanFrame;
};

struct CanFrameHasco
{
    uint32_t  ID;
    uint32_t  DLC;
    uint8_t   DB[8];
};
typedef union
{
	struct
	{
		uint8_t  Som[2];
		uint8_t  Idx;
		uint8_t  Cmd[2];
		uint8_t  Len[2];
		uint8_t  Dat[246];
		uint8_t  Crc;
		uint8_t  Eom[2];
	}Frame;
    uint8_t Byte[256];
}Tun_Soc1000SpiFrame;

/* ETH Interface */typedef struct
{
   uint8_t bms_soc;                    // 电池电量,范围0~100
   uint8_t bms_soh;                    // SOH电池健康度,范围0~100
   float battery_voltage;          // 电池电压，单位：0.01V
   float battery_current;          // 电池电流，单位：0.1A
   float battery_temperature;      // 电池温度,单位：0.1°C
} __attribute__((packed, aligned(1))) BMSData;

typedef struct
{
   float rl_wheel_voltage;         // 电压   单位：0.1V
   float rl_wheel_current;         // 电流 单位：0.1A
   int rl_wheel_drive_temperature; // 驱动器温度 单位：1°C
   int rl_wheel_electrical_machinery_temperature; // 电机温度 单位：1°C
   int rl_wheel_drive_special_space; // 驱动器特殊状态 按照驱动器特殊状态表
} __attribute__((packed, aligned(1))) RLWheelData;

typedef struct
{
   float rr_wheel_voltage;         // 电压
   float rr_wheel_current;         // 电流
   int rr_wheel_drive_temperature; // 驱动器温度
   int rr_wheel_electrical_machinery_temperature; // 电机温度
   int rr_wheel_drive_special_space; // 驱动器特殊状态
} __attribute__((packed, aligned(1))) RRWheelData;

typedef struct
{
   float f_wheel_current;          // 前车轮电流
   int f_wheel_drive_special_space; // 特殊状态 按照驱动器特殊状态表
} __attribute__((packed, aligned(1))) FWheelData;

typedef struct
{
   int bms_working_mode_status;   // 0:正常; 1:警告; 2:保护
   int bms_warning_status;
   int bms_protection_status;
   int bms_charging_status;       // 0:未充电; 1:充电中
} __attribute__((packed, aligned(1))) BMSStatus;

typedef struct
{
   int lid_status;                // 0:盖子关闭; 1:盖子打开
} __attribute__((packed, aligned(1))) LidStatus;

typedef struct
{
   uint8_t error_electrical_machinery; // 电机故障
   uint8_t error_drive;                // 驱动故障
   uint8_t error_communicate;          // 通讯故障
   uint8_t error_other;                // 其他故障
   uint8_t error_battery;              // 电源故障
} __attribute__((packed, aligned(1))) ErrorInfo;

typedef struct
{
   uint8_t rc_toggle_switch;           // 拨动开关
   int left_joy_horiz_axis;        // 左摇杆水平轴
   int left_joy_vert_axis;         // 左摇杆垂直轴
   int joy_left_vra;               // 左旋钮VRA
   int right_joy_horiz_axis;       // 右摇杆水平轴
   int right_joy_vert_axis;        // 右摇杆垂直轴
   int joy_right_vra;              // 右旋钮VRA
} __attribute__((packed, aligned(1))) RemoteControlInfo;

typedef struct
{
   uint8_t black_box_status;           // 0:失败，初始化失败 ; 1:正常，检测到sd卡
   uint8_t front_light_status;         // 0:关闭 ; 1:打开
} __attribute__((packed, aligned(1))) BlackBoxStatus;

typedef struct
{
    int water_spray;           // 喷水状态  0:关闭; 1:打开
    int sweeping;              // 清扫状态 0:关闭; 1:打开
    int lid_status;            // 盖子状态 0:盖子关闭; 1:盖子打开
    uint8_t black_box_status;      // 黑匣子 0:失败，初始化失败 ; 1:正常，检测到sd卡
    uint8_t horn;                  // 蜂鸣器 0:关闭; 1:打开
} __attribute__((packed, aligned(1))) ChassisOtherInfo;
typedef struct
{
    //string  wheel_name                                // "车轮名称"
    int   wheel_id;                                 // "车轮ID"
    float wheel_voltage;                            // "电压   单位：0.1V"
    float wheel_current;                            // "电流   单位：0.1A"
    int   wheel_drive_temperature;                  // "驱动器温度 单位：1°C"
    int   wheel_electrical_machinery_temperature;   // "电机温度   单位：1°C"
    int   wheel_drive_special_space;                // "驱动器特殊状态 按照驱动器特殊状态表"
} __attribute__((packed, aligned(1))) WheelDiagnosisType;

typedef struct
{
    float x_spd;                 // m/s
    float y_spd;                 // m/s
    float theta;                 // radian
    int64_t motor_rpm;               // Motor RPM
    int64_t wheel_rpm;               // Wheel RPM (unit: RPM)
    float wheel_speed;           // m/s
    int64_t wheel_pulse;             // Wheel pulse
    float odom;                  // Odometer reading
} __attribute__((packed, aligned(1))) WheelType;

typedef struct
{
    float max_spd;                   // "最大速度，单位：m/s"
    float min_spd;                   // "最小速度，单位：m/s"
    int aeb_status;                // "当前AEB状态" "0-未触发(最大速度按遥控器速度档设置) 1-允许前后控制 2-只允许前进控制 3-只允许后退控制 4-禁止前后控制"
} __attribute__((packed, aligned(1))) AEBStatusInfo;


typedef struct
{
//    string veh_type;                  // 车辆类型
//    string chassis_type;              // 底盘类型
//    string veh_vin;                   // 车辆vin码
   BMSData bms_info;                 // BMS信息
   BMSStatus bms_status;             // BMS状态信息
//    LightInfo light_info;             // 灯光信息
   ErrorInfo error_info;             // 错误信息
   RemoteControlInfo remote_control_info; // 遥控信息
   ChassisOtherInfo chassis_other_info;   // 其他信息
   WheelDiagnosisType wheel_diagnosic_info[4]; // 轮子诊断信息
   WheelType wheel_info[4];           // 轮子信息
   AEBStatusInfo aeb_status_info;    // aeb状态信息
   uint8_t gear_status;                // 档位信息 0:空档 ; 1:前进档 ; 2:后退档 ; 3:驻车档
   uint8_t control_mode;               // 控制模式 0:待机; 1:遥控; 2:CAN控制; 3:随动; 04:aeb
   uint8_t emergency_stop_status;      // 急停按钮 0: 未触发, 1: 触发
   uint8_t touch_sensor_stop_status;   // 防撞条0: 未触发, 1: 触发
} __attribute__((packed, aligned(1))) VehicleDiagnosisMsg;

typedef struct
{
    uint8_t   vin_index;
    uint64_t car_vin;
    float   x_spd;              // m/s
    float   y_spd;              // m/s
    float   rad_wheel;          // radian
    int64_t left_rpm;           // RPM
    float   left_wheel_speed;   // m/s
    int64_t left_wheel_pulse;   // DR1 一圈 16384, DR2 一圈 4096
    int64_t right_rpm;          // RPM
    float   right_wheel_speed;  // m/s
    int64_t right_wheel_pulse;
    uint8_t   control_mode;              // 0: Standby, 1: Remote Control, 2: CAN Control, 3: Follow, 4: AEB
    uint8_t   rc_toggle_switch;          // Toggle switch
    int       lid_status;                // 0: Lid Closed, 1: Lid Open
    uint8_t   emergency_stop_status;     // 0: Not Triggered, 1: Triggered (Emergency Stop Button)
    uint8_t   touch_sensor_stop_status;  // 0: Not Triggered, 1: Triggered (Collision Sensor)
    int       brake;                     // Brake value
    int       gear_status;               // Gear status
    float     odom;                      // Odometer reading
    WheelType fl_wheel_info;             // Left Front Wheel information
    WheelType fr_wheel_info;             // Right Front Wheel information
    WheelType rl_wheel_info;             // Left Rear Wheel information
    WheelType rr_wheel_info;             // Right Rear Wheel information
} __attribute__((packed, aligned(1))) VehicleStatusMsg;

typedef struct
{
    uint64_t basetime;          
    int8_t aeb_status;          //0 is normal, 1 is slow and 2 is stop for front, 3 is stop for back, 4 is stop for front and back    
    int8_t status;              //十位数:(任务模式  0:无 1:配送 2:建图 3:巡展 4:跟随) ， 个位数:(0:无 1 避障 2：停障) (跟随模式下1开始,2停止)
    int8_t fault;               //0：正常 1:跟随丢失
    float controll_spd;         //m/s
    float controll_eps;         //rad
    float controll_acc;
    float controll_brake;
    float controll_torque;
    int8_t code_controll_base;  //controller 
    int8_t parking_mode;        //0 no parking, 1 parking
    bool reach_target_flag;
    uint8_t wateron;
    uint8_t sweepon;
    //string[] controll_debug;
    //string task_id; 
} __attribute__((packed, aligned(1))) VehicleControlMsg;

typedef struct
{
    float   x_spd           ;  // m/s
    float   y_spd           ;  // m/s 
    float   steer_angle     ;  // 车轮弧度
    float   wheel_diameter  ;  // 车轮直径
    uint8_t gear_status    ;   // 0-空挡 1-前进档 2-后退档 3-驻车档
    uint8_t drive_mode    ;    // 1：单阿克曼 2：双阿克曼 3: 蟹行 
    float fl_speed ;
    float fr_speed ;
    float rl_speed ;
    float rr_speed ;
} __attribute__((packed, aligned(1))) InfoForLocation;

#pragma pack()
#endif 