/*****************************************************************
 * @file			vehicle_type.h
 * @description		vehicle common header
 * @version			V1.05
 * @modified date	2025-06-26

 * @generated time	2025-08-22 15:41:52.650933
 *****************************************************************/

#ifndef __VEHICLE_TYPE_H__
#define __VEHICLE_TYPE_H__

#include <cstdint>
#include <vector>
#include <string>

namespace STARJ
{
  const std::string CR3_Chassis_Type     = "CR3" ;
  const std::string DR3_Chassis_Type     = "DR3" ;
  const std::string DR5_Chassis_Type     = "DR5" ;
  const std::string DR5_V_Chassis_Type   = "DR5_V" ;
  const std::string CR3_MCU_Chassis_Type = "CR3_MCU" ;

  /// DR3 
  const unsigned long DR3_chassisMotionInfo_ci = 0x10b01b2;
  const unsigned long DR3_GearInfo_ci          = 0x10b01c9;
  const unsigned long DR3_DriveMotionInfo_ci   = 0x10b01b7;

  /// CR3
  const unsigned long CR3_chassisMotionInfo_ci = 0x10b01b2;
  const unsigned long CR3_GearInfo_ci          = 0x10b01c6;
  const unsigned long CR3_DriveMotionInfo_ci   = 0x10b01b7;

  /// DR5V
  const unsigned long DR5V_chassisMotionInfo_ci = 0x10b01b2;
  const unsigned long DR5V_GearInfo_ci          = 0x10b01c6;

  /// DR5 
  const unsigned long Real_VehicleStatus_0x502_ic = 0x502;
  const unsigned long RX_ActualMotoSpd_0x505_ic   = 0x505;

// 底盘档位
  // 0-空挡
  // 1-前进档
  // 2-后退档
  // 3-驻车档
  struct ChassisGear
  {
    enum : uint8_t
    {
      N = 0, 
      D = 1, 
      R = 2, 
      P = 3, 
    };
    uint8_t value;
  };

// 协议档位
  // 0x0:未知
  // 0x1:P档
  // 0x2:R档
  // 0x3:N档
  // 0x4:D档
  struct ProtocolGear
  {
    enum : uint8_t
    {
      UNKNOWN = 0, 
      P = 1,       
      R = 2,       
      N = 3,       
      D = 4,       
    };
    uint8_t value;
  };

} // namespace STARJ

#endif

