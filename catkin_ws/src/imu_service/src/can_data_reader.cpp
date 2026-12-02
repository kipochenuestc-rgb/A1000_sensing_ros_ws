
#include "can_data_reader.hpp"
using namespace std::chrono;
using namespace std;
using namespace NewEagle;
using namespace udp;

void CanDataReader::receiveCanData() 
{
    RCLCPP_INFO(logger_, "Enter receiving thread...");
    CanFrame frame;
    while (running_.load())
    {
        if (can_driver_->read(&frame) == false)
        {
            continue;
        }

        if (chassis_type_ == CR3_Chassis_Type || chassis_type_ == DR5_V_Chassis_Type)
        {
            DR5VprocessMessage(&frame);
        }
        else if (chassis_type_ == DR3_Chassis_Type)
        {
            DR3processMessage(&frame);
        }
        else if (chassis_type_ == DR5_Chassis_Type)
        {
            DR5processMessage(&frame);
        }
        else
        {
            LOG_DT_EVERY_MS_WITH_FPS(logger_, 1000, "chassis type error");
        }
    }
}

uint8_t CanDataReader::calculateCRC(const uint8_t* data, size_t length) {
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        crc += data[i];
    }
    return crc & 0xFF; // 取低 8 位
}

DataBean CanDataReader::get_can_data() { //added
    std::lock_guard<std::mutex> lock(data_mutex_);
    auto result = DT_EVERY_2CALLS(50);
    if (result.triggered)
    {
        RCLCPP_ERROR(logger_, "get can data time out : %ld ms ", result.elapsed_ms);
    }
    return *data_bean_;
}

SendQXdataStr CanDataReader::get_data()
{
    DataBean tmp_data = get_can_data();
    SendQXdataStr data;

    // 帧头
    data.start[0] = 0xAA;
    data.start[1] = 0x55;
    // 命令
    data.cmd = 0x03;
    // 数据域长度
    data.datasize = 0x09;
    // 计算车速 ( m/s 转 km/h)
    float avg_speed_m_s = std::abs((tmp_data.left_wheel_speed + tmp_data.right_wheel_speed) / 2.0f); // 取绝对值
    float speed_kmph = avg_speed_m_s * 3.6;                                                          // m/s 到 km/h 的转换
    data.VehSpdAvg = static_cast<uint32_t>(speed_kmph / 0.015625);
    
    // 档位转换
    uint8_t protocol_gear_status = tmp_data.gear_status; // 默认未知
    
    data.TrShftLvrPos = protocol_gear_status;

    // 保留字节
    data.reserve = 0xFFFFFFFF;

    // CRC 校验
    uint8_t crc = calculateCRC(reinterpret_cast<const uint8_t *>(&data.VehSpdAvg), 9);
    data.CRC = crc;

    // 尾帧
    data.Tail[0] = 0xBB;
    data.Tail[1] = 0x33;

    return data;
}

void CanDataReader::DR5VprocessMessage(BaseCanFrame *frameMsg)
{
    uint32_t id = frameMsg->id();
    auto dbcMsg = dbc.GetMessageById(id);
    if (dbcMsg != nullptr)
    {
        dbcMsg->SetFrame(*frameMsg);
        if (id == DR5V_chassisMotionInfo_ci)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            auto x_spd              = (dbcMsg->GetSignal("x_speed")->GetResult());                               // m/s
            auto y_spd              = (dbcMsg->GetSignal("y_speed")->GetResult());                               // m/s
            auto steer_angle_center = static_cast<float>(dbcMsg->GetSignal("steer_angle_center")->GetResult());

            data_bean_->ts                = rclcpp::Clock().now().seconds();
            data_bean_->x_spd             = std::abs(x_spd);
            data_bean_->y_spd             = y_spd;
            data_bean_->steer_angle       = steer_angle_center;
            if (chassis_type_ == DR5_V_Chassis_Type)
            {
                data_bean_->left_wheel_speed = std::abs(x_spd);
                data_bean_->right_wheel_speed = std::abs(x_spd);
            }
  
            auto result = DT_EVERY_2CALLS(100);
            if (result.triggered)
            {
                RCLCPP_ERROR(logger_, "recv can data  signal time out : %ld ms, cur_ts: %lf", result.elapsed_ms, data_bean_->ts);
            }

            LOG_DT_EVERY_MS_WITH_FPS(logger_, 10000,
                                     "x_spd:%f , y_spd:%f , steer_angle_center:%f , gear_status:%d ,hasRecvDiameterSignal:%d , mWheelDiameterM:%f, mMotorDecRatio:%f",
                                     x_spd, y_spd, steer_angle_center, data_bean_->gear_status, hasRecvDiameterSignal, mWheelDiameterM, mMotorDecRatio);
        }
        else if (id == DR5V_GearInfo_ci)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            uint8_t gear_ = (uint8_t)(dbcMsg->GetSignal("gear_status")->GetResult());
            data_bean_->gear_status = ConvertGearStatus(gear_);
        }
        if (id == DR5V_DriveMotionInfo_ci)
        {
            if (chassis_type_ == CR3_Chassis_Type )
            {

                if (hasRecvDiameterSignal)
                {
                    std::lock_guard<std::mutex> lock(data_mutex_);
                    int8_t drive_index = (int)dbcMsg->GetSignal("drive_index")->GetResult(); // 右上 1左上 2右下 3左下
                    int32_t wheel_pulse = dbcMsg->GetSignal("drive_position_pulse")->GetResult();
                    int16_t drive_wheel_rpm = dbcMsg->GetSignal("drive_wheel_rpm")->GetResult();

                    float wheel_speed = RPM_DIA_DEC_2_SPD(drive_wheel_rpm, mWheelDiameterM, mWheelDiameterM);

                    // if (drive_index == 0)
                    // {
                    //     data_bean_->right_wheel_speed = std::abs(wheel_speed);
                    // }
                    // else if (drive_index == 1)
                    // {
                    //     data_bean_->left_wheel_speed = std::abs(wheel_speed);
                    // }
                    // else if (drive_index == 2)
                    // {
                    //     data_bean_->rr_speed = wheel_speed;
                    // }
                    // else if (drive_index == 3)
                    // {
                    //     data_bean_->rl_speed = wheel_speed;
                    // }
                }
            }
        }
        if (id == DR5V_VehicleParamInfo_ci)
        {
            if (!hasRecvDiameterSignal)
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                int16_t vehicle_wheel_diameter_mm  = dbcMsg->GetSignal("vehicle_wheel_diameter")->GetResult();
                mMotorDecRatio             = dbcMsg->GetSignal("motor_dec_ratio")->GetResult();
                mWheelDiameterM            = vehicle_wheel_diameter_mm / 1000.0f;                // mm to m
                data_bean_->wheel_diameter = mWheelDiameterM;
                hasRecvDiameterSignal      = true;
                RCLCPP_INFO(logger_, "get the mWheelDiameterM: %f,mMotorDecRatio:%f", mWheelDiameterM, mMotorDecRatio);
            }
        }
        // if (id == DR5V_SteerInnerAngleInfo_010B01C5_ci)
        // {
        //     std::lock_guard<std::mutex> lock(data_mutex_);
        //     int16_t steer_real_inner_angle_front = dbcMsg->GetSignal("steer_real_inner_angle_front")->GetResult();
        //     int32_t steer_real_inner_angle_rear = dbcMsg->GetSignal("steer_real_inner_angle_rear")->GetResult();
        //     data_bean_->fl_steer_angle = steer_real_inner_angle_front;
        //     data_bean_->fr_steer_angle = steer_real_inner_angle_front;
        //     data_bean_->rl_steer_angle = steer_real_inner_angle_rear;
        //     data_bean_->rr_steer_angle = steer_real_inner_angle_rear;
        // }
    }
}

void CanDataReader::DR5processMessage(BaseCanFrame *frameMsg)
{
    uint32_t id = frameMsg->id();
    auto dbcMsg = dbc.GetMessageById(id);
    if (dbcMsg != nullptr)
    {
        dbcMsg->SetFrame(*frameMsg);
        if (id == RX_ActualMotoSpd_0x505_ic)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            auto RX_ActualMotoSpdF = dbcMsg->GetSignal("RX_ActualMotoSpdF")->GetResult();
            auto RX_ActualMotoSpdB = dbcMsg->GetSignal("RX_ActualMotoSpdB")->GetResult();

            float spd_abs = calc_b_spd_m_s(RX_ActualMotoSpdB);
            data_bean_->left_wheel_speed = spd_abs;
            data_bean_->right_wheel_speed = spd_abs;
            data_bean_->ts  = rclcpp::Clock().now().seconds();
            auto result = DT_EVERY_2CALLS(100);
            if (result.triggered)
            {
                RCLCPP_ERROR(logger_, "recv can data 0x505 signal time out : %ld ms ", result.elapsed_ms);
            }
        }
        else if (id == Real_VehicleStatus_0x502_ic)
        {
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                // auto front_wteer_Angle = (dbcMsg->GetSignal("RX_ActualSteeringAngleF")->GetResult()) * 3.1415926 / 180.0;
                // auto rear_wteer_Angle = (dbcMsg->GetSignal("RX_ActualSteeringAngleB")->GetResult()) * 3.1415926 / 180.0;
                // data_bean_->fl_steer_angle = front_wteer_Angle;
                // data_bean_->fr_steer_angle = front_wteer_Angle;
                // data_bean_->rl_steer_angle = rear_wteer_Angle;
                // data_bean_->rr_steer_angle = rear_wteer_Angle;

                // chassis:  
                uint8_t gear_ = dbcMsg->GetSignal("RX_ActualGearSts")->GetResult(); // 1：R档 2：N档 3：D档
  
                // dr5 底盘档位 // 1：R档 2：N档 3：D档
                // 协议档位 // 0x0:未知 0x1:P档  0x2:R档  0x3:N档 0x4:D档
                    
                // 档位转换
                switch (gear_)
                {
                case 0:   // 无
                    data_bean_->gear_status = 0x0; 
                    break;
                case 1:                         
                    data_bean_->gear_status = 0x2;  
                    break;
                case 2:                        
                    data_bean_->gear_status = 0x3;
                    break;
                case 3:                        
                    data_bean_->gear_status = 0x4; 
                    break;
                default:
                    data_bean_->gear_status = 0x0; 
                    break;
                }

                auto result = DT_EVERY_2CALLS(100);
                if (result.triggered)
                {
                    RCLCPP_ERROR(logger_, "recv can data 0x502 signal time out : %ld ms ", result.elapsed_ms);
                }
            }
        }
    }
}


void CanDataReader::DR3processMessage(BaseCanFrame *frameMsg)
{
    uint32_t id = frameMsg->id();
    auto dbcMsg = dbc.GetMessageById(id);
    if (dbcMsg != nullptr)
    {
        dbcMsg->SetFrame(*frameMsg);
        if (id == DR3_DriveMotionInfo_ci)
        {
            int32_t wheel_pulse = dbcMsg->GetSignal("wheel_pulse")->GetResult();
            int16_t drive_wheel_rpm = dbcMsg->GetSignal("drive_wheel_rpm")->GetResult();
            int8_t drive_No = (int)dbcMsg->GetSignal("drive_No")->GetResult();
            float wheel_speed = RPM_2_SPEED(drive_wheel_rpm, wheel_radius);
            if (drive_No == 0 || drive_No == 1)
            {
                 {
                    std::lock_guard<std::mutex> lock(data_mutex_);
                    if (drive_No == 0)
                    {
                        data_bean_->left_wheel_speed = wheel_speed;
                        // data_bean_->left_wheel_pulse = wheel_pulse;

                        // LOG_DT_EVERY_MS_WITH_FPS(logger_, 5000, "drive_No:%d , left_wheel_speed: %f, left_wheel_pulse: %d",
                        //                          drive_No, data_bean_->left_wheel_speed , data_bean_->left_wheel_pulse);
                    }
                    else if (drive_No == 1)
                    {
                        data_bean_->right_wheel_speed = wheel_speed;
                        // data_bean_->right_wheel_pulse = wheel_pulse;
                        // LOG_DT_EVERY_MS_WITH_FPS(logger_, 5000, "drive_No:%d , right_wheel_speed: %f, right_wheel_pulse: %d",
                        //                          drive_No, data_bean_->right_wheel_speed , data_bean_->right_wheel_pulse);
                    }
					data_bean_->ts  = rclcpp::Clock().now().seconds();
                }
            }
        }
        // else if (id == DR3_chassisMotionInfo_ci){
        //     std::lock_guard<std::mutex> lock(data_mutex_);
        //     auto steerAngle = static_cast<float>(dbcMsg->GetSignal("rad_wheel")->GetResult());
        //     data_bean_->fl_steer_angle = steerAngle ;
        //     data_bean_->fr_steer_angle = steerAngle ;
        //     data_bean_->fr_steer_angle = 0.0 ;
        //     data_bean_->fr_steer_angle = 0.0 ;

        // }
        else if (id == DR3_GearInfo_ci)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            // chassis:  0-空挡 1-前进档 2-后退档 3-驻车档
            uint8_t gear_  = (uint8_t)(dbcMsg->GetSignal("gear_status")->GetResult());
            data_bean_->gear_status = ConvertGearStatus(gear_);
        }
    }
}

void CanDataReader::connect_can()
{
    while (running_.load())
    {
        try
        {
            RCLCPP_INFO(logger_, "can connect start");
            can_driver_->connect();
            RCLCPP_INFO(logger_, "can connect success");
            break;
        }
        catch (const char *exp)
        {
        RCLCPP_ERROR(logger_, "can connect fail");

            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

bool CanDataReader::init_dbc(string dbc_file_path)
{
    try
    {
        if (std::filesystem::exists(dbc_file_path))
        {
            std::ifstream f;
            f.open(dbc_file_path);
            if (!f.is_open())
            {
                RCLCPP_ERROR(logger_, "can not open file , path:%s", dbc_file_path.c_str());
                return false;
            }
            std::string dbc_text = "";
            std::string line;
            while (std::getline(f, line))
            {
                dbc_text = dbc_text + line.c_str() + "\n";
            }
            DbcBuilder dbcbuild;
            dbc = dbcbuild.NewDbc(dbc_text);
            auto count = dbc.GetMessageCount();
            RCLCPP_INFO(logger_, "msg count: %d", count);
            f.close();
            return true;
        }
        else
        {
            RCLCPP_ERROR(logger_, "File does not exist, path:%s", dbc_file_path.c_str());
            return false;
        }
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(logger_, "Exception occurred: %s", e.what());
        return false;
    }
}

void CanDataReader::start(const std::shared_ptr<rclcpp::Node> &node)
{
    this->node_        = node;
    chassis_type_       = this->node_->get_parameter("chassis_type").as_string();
    string locl_dbc_file_path = this->node_->get_parameter("dbc_file_path").as_string();
    string package_name       = this->node_->get_parameter("package_name").as_string();
    this->node_->get_parameter("can_interface", can_interface);
    this->node_->get_parameter("wheel_radius", wheel_radius);
    this->node_->get_parameter("recv_ip", recv_ip);
    this->node_->get_parameter("send_ip", send_ip);
    this->node_->get_parameter("port", port);
    this->node_->get_parameter("is_print_log", is_print_log);
    std::string package_share_directory = ament_index_cpp::get_package_share_directory(package_name.c_str());
    dbc_file_path = package_share_directory + locl_dbc_file_path;
    
    RCLCPP_INFO(logger_, "chassis_type :%s",chassis_type_.c_str());
    RCLCPP_INFO(logger_, "dbc_file_path :%s",dbc_file_path.c_str());
    RCLCPP_INFO(logger_, "package_name :%s",package_name.c_str());
    RCLCPP_INFO(logger_, "can_interface :%s",can_interface.c_str());
    RCLCPP_INFO(logger_, "wheel_radius :%f",wheel_radius);


    data_bean_ = std::make_unique<DataBean>();
    running_.store(true);

    if (chassis_type_ == CR3_MCU_Chassis_Type || chassis_type_ == YC4_MCU_Chassis_Type) {
      InitSocketUDP();
      can_recv_thread = std::make_unique<std::thread>(&CanDataReader::RecvMcuData, this);
    } else {
      can_driver_ = std::make_unique<CanBus>(can_interface);
      init_dbc(dbc_file_path);
      connect_can();
      can_recv_thread = std::make_unique<std::thread>(&CanDataReader::receiveCanData, this);
    }
}

void CanDataReader::RecvMcuData()
{

    while (running_.load() && rclcpp::ok())
    {
        int ret = udpSocket_->Receive(&info_for_loc_msg, udpSocket_->socket_fd_1);

        if (ret > 0)
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            float x_spd                = info_for_loc_msg.x_spd; // m/s
            data_bean_->x_spd          = std::abs(x_spd);
            data_bean_->ts             = rclcpp::Clock().now().seconds();
            data_bean_->y_spd          = info_for_loc_msg.y_spd;
            data_bean_->steer_angle    = info_for_loc_msg.steer_angle;
            data_bean_->wheel_diameter = info_for_loc_msg.wheel_diameter;

            if (chassis_type_ == CR3_MCU_Chassis_Type) {
                data_bean_->left_wheel_speed = std::abs(x_spd);
                data_bean_->right_wheel_speed = std::abs(x_spd);
            } else if (chassis_type_ == YC4_MCU_Chassis_Type){
                data_bean_->left_wheel_speed  = std::abs(info_for_loc_msg.fl_speed);
                data_bean_->right_wheel_speed = std::abs(info_for_loc_msg.fr_speed);
            }

            //   data_bean_->left_wheel_speed  = std::abs(info_for_loc_msg.fl_speed);
            //   data_bean_->right_wheel_speed = std::abs(info_for_loc_msg.fr_speed);
            uint8_t gear_ = info_for_loc_msg.gear_status;; 
            data_bean_->gear_status = ConvertGearStatus(gear_);
                
            auto result = DT_EVERY_2CALLS(100);
            if (result.triggered) {
                RCLCPP_ERROR(logger_, "recv mcu data  time out : %ld ms ",
                            result.elapsed_ms);
            }

            if (is_print_log) {
                RCLCPP_INFO(logger_, "CAN data received, gear: %d, data_bean_gear:%d , x_spd: %f, steer_angle: %f, fl_speed: %f, fr_speed: %f",
                            gear_, data_bean_->gear_status, info_for_loc_msg.x_spd, info_for_loc_msg.steer_angle, info_for_loc_msg.fl_speed, info_for_loc_msg.fr_speed);
            }

            LOG_DT_EVERY_MS_WITH_FPS(logger_, 5000,
                                    "udp recv info_for_loc_msg, x_spd:%f, steer_angle:%f , gear_status:%d",
                                    info_for_loc_msg.x_spd, info_for_loc_msg.steer_angle ,data_bean_->gear_status);
        }
        else
        {
            if (running_.load() && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                LOG_ERROR_DT_EVERY_MS_WITH_FPS(logger_, 10000, "Receive CAN1 error");
            }
        }
        std::this_thread::sleep_for(5ms);
    }
}

uint8_t CanDataReader::ConvertGearStatus(const uint8_t gear)
{
    // 底盘档位  0:空挡 1:前进档 2:后退档 3:驻车档
    // 协议档位  0:未知 1:P档   2:R档    3:N档   4:D档
    switch (gear)
    {
        case STARJ::ChassisGear::N:
            return STARJ::ProtocolGear::N;
        case STARJ::ChassisGear::D:
            return STARJ::ProtocolGear::D;
        case STARJ::ChassisGear::R:
            return STARJ::ProtocolGear::R;
        case STARJ::ChassisGear::P:
            return STARJ::ProtocolGear::P;
        default:
            return STARJ::ProtocolGear::UNKNOWN;
    }
}

void CanDataReader::InitSocketUDP() {
  udpSocket_ = std::make_unique<SocketUDP>();
  if (udpSocket_->Init1(recv_ip.c_str(), port, send_ip.c_str(), port) != 0) {
    RCLCPP_ERROR(logger_, "Failed to initialize UDP1 socket , recv_ip: %s,  send_ip: %s, port: %d",
                 recv_ip.c_str(), send_ip.c_str(), port);
  } else {
    RCLCPP_INFO(logger_, "UDP1 socket initialized");
  }
  udpSocket_->Start();
}

CanDataReader::CanDataReader()
{
}

void CanDataReader::Stop()
{
    std::call_once(hasco_stop_once_, [this]() {
        running_.store(false);
        // UDP 和 CAN 均有接收超时，无新数据时也能离开循环并完成 join。
        if (can_recv_thread && can_recv_thread->joinable()) can_recv_thread->join();
        if (udpSocket_) udpSocket_->Stop();
        if (can_driver_) can_driver_->disconnect();
        // 打破驱动拥有底盘读取器、读取器又持有驱动的 shared_ptr 环。
        node_.reset();
    });
}

CanDataReader::~CanDataReader()
{
    Stop();
}

