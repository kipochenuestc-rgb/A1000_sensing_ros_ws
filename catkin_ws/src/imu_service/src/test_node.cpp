#include <iostream>
#include <fstream>
#include <memory>
#include <thread>
#include <chrono>
#include <queue>
#include <mutex>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "xbrain_msgs/msg/chassis_can_type.hpp"

#include "ESKF/eskf.h"
#include "ESKF/imu_tool.h"
#include "ESKF/gps_tool.h"
#include "ESKF/wheel_tool.h"
#include "ESKF/observability_analysis.h"

#include <iomanip>
#include <condition_variable>
#include "common.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2_msgs/msg/tf_message.hpp"
#include <tf2_eigen/tf2_eigen.hpp>
#include "ESKF/common_tool.h"


std::condition_variable sig_buffer;
//sub
rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
rclcpp::Subscription<xbrain_msgs::msg::ChassisCanType>::SharedPtr sub_wheel_;
// pub
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub2_;

std::shared_ptr<ErrorStateKalmanFilter> eskf_ptr_;
std::shared_ptr<ErrorStateKalmanFilter> eskf_ptr2_;

std::shared_ptr<ErrorStateKalmanFilter> eskf_gps_ptr_;

std::shared_ptr<IMUTool> imu_flow_ptr_;
std::shared_ptr<GPSTool> gps_flow_ptr_;
std::shared_ptr<WheelTool> wheel_flow_ptr_;

ObservabilityAnalysis observability_analysis;//可观测度分析工具

std::deque<IMUData> imu_data_buff_;
std::deque<GPSData> gps_data_buff_;
std::deque<WHEELData> wheel_data_buff_;

IMUData curr_imu_data_;
GPSData curr_gps_data_;

bool use_observability_analysis_ = false;//是否进行可观测度分析

const std::string config_file_path_;
const std::string data_file_path_;

// params
double acc_noise_;
double gyro_noise_;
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


bool only_prediction_{false};
bool use_earth_model_{false};
bool enable_vis_{false};

std::string mode_;
std::string data_folder_;

std::string imu_topic_;
std::string wheel_topic_;
std::string odom_topic_;

std::string chassis_type_;

double arkermann_l_;
double arkermann_b_;

// std::queue<ImuDataPtr> imu_buffer_;
// std::queue<WheelDataPtr> wheel_buffer_;

std::unique_ptr<std::thread> t0_;
std::unique_ptr<std::thread> t1_;

ImuDataPtr curr_imu_ptr_{nullptr};
WheelDataPtr curr_wheel_ptr_{nullptr};

int imu_type_;
Eigen::Matrix4d extrinT_Imu2Body_ = Eigen::Matrix4d::Identity();
Eigen::Vector3d wheel_posi_ = Eigen::Vector3d(0.0, 0.0, 0.0);
Eigen::Vector3d wheel_posi2_ = Eigen::Vector3d(0.0, 0.0, 0.0);

void SigHandle(int sig)
{
    std::cout << "catch sig %d" << sig << std::endl;
    sig_buffer.notify_all();
    rclcpp::shutdown();
}

class SmoothOdometry : public rclcpp::Node
{
public: 
    SmoothOdometry(const rclcpp::NodeOptions &options = rclcpp::NodeOptions()) : Node("himu_service_test", options)
    {
        this->declare_parameter<double>("acc_noise", 0.0);
        this->declare_parameter<double>("gyro_noise", 0.0);
        this->declare_parameter<double>("acc_bias_noise", 0.0);
        this->declare_parameter<double>("gyro_bias_noise", 0.0);
        this->declare_parameter<std::string>("mode", "offline");
        this->declare_parameter<std::string>("data_folder", "");
        this->declare_parameter<double>("earth_rotation_speed", 0.0);
        this->declare_parameter<double>("position_error_prior_std", 0.0);
        this->declare_parameter<double>("velocity_error_prior_std", 0.0);
        this->declare_parameter<double>("rotation_error_prior_std", 0.0);
        this->declare_parameter<bool>("only_prediction", 0.0);
        this->declare_parameter<bool>("use_earth_model", 0.0);
        this->declare_parameter<bool>("enable_vis", 0.0);
        this->declare_parameter<std::string>("imu_topic", "");
        this->declare_parameter<std::string>("wheel_topic", "");
        this->declare_parameter<std::string>("odom_topic", "");

        this->declare_parameter<double>("wheel_radius", 0.0);
        this->declare_parameter<double>("wheel_distance", 0.0);
        this->declare_parameter<int>("imu_type", 0.0);
        this->declare_parameter<std::string>("chassis_type", "");

        this->get_parameter_or<double>("acc_noise", acc_noise_, 0.0);
        this->get_parameter_or<double>("acc_noise", gyro_noise_, 0.0);
        this->get_parameter_or<double>("acc_noise", acc_bias_noise_, 0.0);
        this->get_parameter_or<double>("acc_noise", gyro_bias_noise_, 0.0);
        this->get_parameter_or<std::string>("mode", mode_, "");
        this->get_parameter_or<std::string>("data_folder", data_folder_, "");
        this->get_parameter_or<double>("earth_rotation_speed", earth_rotation_speed_, 0.0);

        this->get_parameter_or<double>("position_error_prior_std", position_error_prior_std_, 0.0);
        this->get_parameter_or<double>("velocity_error_prior_std", velocity_error_prior_std_, 0.0);
        this->get_parameter_or<double>("rotation_error_prior_std", rotation_error_prior_std_, 0.0);

        this->get_parameter_or<bool>("only_prediction", only_prediction_, 0.0);
        this->get_parameter_or<bool>("use_earth_model", use_earth_model_, 0.0);
        this->get_parameter_or<bool>("enable_vis", enable_vis_, 0.0);

        this->get_parameter_or<std::string>("imu_topic", imu_topic_, "");
        this->get_parameter_or<std::string>("wheel_topic", wheel_topic_, "");
        this->get_parameter_or<std::string>("odom_topic", odom_topic_, "");
        this->get_parameter_or<double>("wheel_radius", wheel_radius_, 0.0);
        this->get_parameter_or<double>("wheel_distance", wheel_distance_, 0.0);
        this->get_parameter_or<int>("imu_type", imu_type_, 0.0);
        this->get_parameter_or<std::string>("chassis_type", chassis_type_, "");

        double tick_per_m = 2 * M_PI * wheel_radius_ / 4096;

        RCLCPP_INFO(this->get_logger(), "acc_noise: %lf, gyro_noise: %lf", acc_noise_, gyro_noise_);
        RCLCPP_INFO(this->get_logger(), "acc_bias_noise: %lf, gyro_bias_noise: %lf", acc_bias_noise_, gyro_bias_noise_);
        RCLCPP_INFO(this->get_logger(), "mode: %s", mode_.c_str());
        RCLCPP_INFO(this->get_logger(), "data_folder: %s", data_folder_.c_str());
        RCLCPP_INFO(this->get_logger(), "tick_per_m: %lf", tick_per_m);

        RCLCPP_INFO(this->get_logger(), "pvq std err: %lf, %lf, %lf",
                position_error_prior_std_, velocity_error_prior_std_, rotation_error_prior_std_);

        RCLCPP_INFO(this->get_logger(), "use earth model: %d, only_prediction: %d, enable_vis: %d", 
                use_earth_model_, only_prediction_, enable_vis_);

        RCLCPP_INFO(this->get_logger(), "imu_topic: %s, type: %d, wheel_topic: %s, odom_topic: %s", 
                imu_topic_.c_str(), imu_type_, wheel_topic_.c_str(), odom_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "wheel_radius: %lf, wheel_distance: %lf", wheel_radius_, wheel_distance_);

        double x = 0.0, y = 0.0, z = 0.0;
        const Eigen::Vector3d I_p_Gps(x, y, z);

        if (chassis_type_ == "DR5" || chassis_type_ == "DR5_V") {
            arkermann_l_ = 0.95;
            arkermann_b_ = 0.726;
        } else if (chassis_type_ == "CR3") {
            arkermann_l_ = 1.01;
            arkermann_b_ = 0.86;
        }

        RCLCPP_INFO(this->get_logger(), "arkermann_l_: %lf, arkermann_b_: %lf", arkermann_l_, arkermann_b_);
        Init();
        if (mode_ == "offline") {
            std::string imu_csv_path = data_folder_ + "/imu.csv";
            std::string wheel_csv_path = data_folder_ + "/wheel.csv";
            std::string gps_csv_path = data_folder_ + "/gps.csv";
            imu_flow_ptr_->ReadIMUData(imu_csv_path, imu_data_buff_, 1);
            gps_flow_ptr_->ReadGPSData(gps_csv_path, gps_data_buff_, 1);
            wheel_flow_ptr_->ReadWheelData(wheel_csv_path, wheel_data_buff_, 1);

            t0_ = std::make_unique<std::thread>(std::bind(&SmoothOdometry::Run, this));
            t0_->detach();
        }
        else if (mode_ == "online") {
            // Subscribe topics.
            RCLCPP_INFO(get_logger(), "Online Mode!!! ");
            sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::SensorDataQoS(),
                                    std::bind(&SmoothOdometry::ImuCbk, this, std::placeholders::_1));

            sub_wheel_ = this->create_subscription<xbrain_msgs::msg::ChassisCanType>(wheel_topic_, rclcpp::SensorDataQoS(),
                                    std::bind(&SmoothOdometry::WheelCbk, this, std::placeholders::_1));
            odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::SensorDataQoS());
            odom_pub2_ = create_publisher<nav_msgs::msg::Odometry>("/Data_odom2", rclcpp::SensorDataQoS());
        }
    }

    ~SmoothOdometry() {
    }

private:
    void Init() {
        RCLCPP_INFO(get_logger(), "Start Init !!! ");
        imu_flow_ptr_ = std::make_shared<IMUTool>(static_cast<ImuType>(imu_type_));
        gps_flow_ptr_ = std::make_shared<GPSTool>();
        wheel_flow_ptr_ = std::make_shared<WheelTool>(wheel_radius_, wheel_distance_);
        eskf_ptr_ = std::make_shared<ErrorStateKalmanFilter>(earth_rotation_speed_);
        eskf_ptr_->SetCovarianceP(position_error_prior_std_, velocity_error_prior_std_, rotation_error_prior_std_,
                                gyro_bias_noise_, acc_bias_noise_);

        eskf_ptr_->SetCovarianceR(gps_position_x_std_, gps_position_y_std_, gps_position_z_std_);
        eskf_ptr_->SetCovarianceQ(gyro_noise_, acc_noise_);

        eskf_ptr_->SetUse_earth_model_flag(false);
        eskf_ptr_->SetWheelDistance(wheel_distance_);
        eskf_ptr_->SetChassisParam(arkermann_l_, arkermann_b_);


        eskf_ptr2_ = std::make_shared<ErrorStateKalmanFilter>(earth_rotation_speed_);
        eskf_ptr2_->SetCovarianceP(position_error_prior_std_, velocity_error_prior_std_, rotation_error_prior_std_,
                                gyro_bias_noise_, acc_bias_noise_);

        eskf_ptr2_->SetCovarianceR(gps_position_x_std_, gps_position_y_std_, gps_position_z_std_);
        eskf_ptr2_->SetCovarianceQ(gyro_noise_, acc_noise_);

        eskf_ptr2_->SetUse_earth_model_flag(false);
        eskf_ptr2_->SetWheelDistance(wheel_distance_);
        eskf_ptr2_->SetChassisParam(arkermann_l_, arkermann_b_);
    }

    void Run() {
        std::string out_csv_path = data_folder_ + "/imu_out.csv";
        std::ofstream outcsv(out_csv_path);
        outcsv << "timestamp,x,y,z,vx,vy,vz,yaw,pitch,roll" << std::endl;

        RCLCPP_INFO(get_logger(), "Start Run!!! %ld", imu_data_buff_.size());
        auto imu_data_buf = imu_data_buff_;
        auto wheel_data_buf = wheel_data_buff_;

        while (!imu_data_buf.empty() && !wheel_data_buf.empty()) {   
            const auto& curr_imu_data = imu_data_buf.front();
            const auto& curr_wheel_data = wheel_data_buf.front();
            if (!eskf_ptr_->IsInitialized()) {
                if (!eskf_ptr_->Init(curr_wheel_data, curr_imu_data)) {
                    if (curr_imu_data.timestamp < curr_wheel_data.timestamp) {
                        // RCLCPP_INFO(get_logger(), "discard imu: %lf", curr_imu_data.timestamp);
                        imu_data_buf.pop_front();
                    } else {
                        // RCLCPP_INFO(get_logger(), "discard wheel: %lf", curr_wheel_data.timestamp);
                        wheel_data_buf.pop_front();
                    }
                    continue;
                }
                imu_data_buf.pop_front();
                wheel_data_buf.pop_front();
                continue;
            }

            if (curr_imu_data.timestamp < curr_wheel_data.timestamp) {
                // RCLCPP_INFO(get_logger(), "enter imu: %lf", curr_imu_data.timestamp);
                eskf_ptr_->Predict(curr_imu_data);
                imu_data_buf.pop_front();
            } else {
                // RCLCPP_INFO(get_logger(), "enter wheel: %lf", curr_wheel_data.timestamp);
                // eskf_ptr_->CorrectWheel(curr_wheel_data);
                wheel_data_buf.pop_front();
                if (eskf_ptr_->CorrectWheel(curr_wheel_data)) {

                }
            }

            // double yaw,pitch,roll;
            // dcm2ang(R, yaw, pitch, roll);
            // outcsv << ts << ","
            //     << pose(0, 3) << "," << pose(1, 3) << "," << pose(2, 3) << ","
            //     << vel.x() << "," << vel.y() << "," << vel.z() << ","
            //     << yaw << "," << pitch << "," << roll << std::endl;
        }

        RCLCPP_INFO(get_logger(), "Finish Run!!!");
    }

    void ImuCbk(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        ImuDataPtr imu_data_ptr = std::make_shared<IMUData>();
        std::string frame_id = msg->header.frame_id;
        imu_data_ptr->timestamp = get_time_sec(msg->header.stamp);
        // RCLCPP_INFO(get_logger(), "imu ts: %lf", imu_data_ptr->timestamp);
        if (frame_id == "Imu_qx") {
            imu_data_ptr->angle_velocity << msg->angular_velocity.x, 
                                        msg->angular_velocity.y,
                                        msg->angular_velocity.z;

            imu_data_ptr->linear_accel << msg->linear_acceleration.x, 
                                        msg->linear_acceleration.y,
                                        msg->linear_acceleration.z;
        } else {
            imu_data_ptr->angle_velocity << msg->angular_velocity.x * M_PI / 180.0, 
                                        msg->angular_velocity.y * M_PI / 180.0,
                                        msg->angular_velocity.z * M_PI / 180.0;

            imu_data_ptr->linear_accel << msg->linear_acceleration.x * G_m_s2, 
                                        msg->linear_acceleration.y * G_m_s2,
                                        msg->linear_acceleration.z * G_m_s2;
        }

        curr_imu_ptr_ = imu_data_ptr;
        if (!eskf_ptr_->IsInitialized() && curr_wheel_ptr_ != nullptr) {
            if (eskf_ptr_->Init(*curr_wheel_ptr_, *curr_imu_ptr_)) {
                RCLCPP_INFO(get_logger(), "Imu Wheel Initialized !");
            }
        }

        if (eskf_ptr_->IsInitialized()) {
            eskf_ptr_->Predict(*curr_imu_ptr_);
        }


        if (true) {
            if (!eskf_ptr2_->IsInitialized() && curr_wheel_ptr_ != nullptr) {
                if (eskf_ptr2_->Init(*curr_wheel_ptr_, *curr_imu_ptr_)) {
                    RCLCPP_INFO(get_logger(), "Imu2 Wheel2 Initialized !");
                }
            }

            if (eskf_ptr2_->IsInitialized()) {
                eskf_ptr2_->Predict(*curr_imu_ptr_);
            }
        }
    }

    void WheelCbk(const xbrain_msgs::msg::ChassisCanType::ConstSharedPtr& msg) {
        WheelDataPtr wheel_data_ptr = std::make_shared<WHEELData>();
        wheel_data_ptr->timestamp = get_time_sec(msg->header.stamp);
        double x_spd = msg->x_spd;
        wheel_data_ptr->total_tick_l = msg->left_wheel_pulse;
        wheel_data_ptr->total_tick_r = msg->right_wheel_pulse;
        wheel_data_ptr->left_rpm = msg->left_wheel_speed;
        wheel_data_ptr->right_rpm = msg->right_wheel_speed;
        // wheel_data_ptr->left_rpm = msg->left_rpm * 0.002384729;
        // wheel_data_ptr->right_rpm = msg->right_rpm * 0.002384729;
        wheel_data_ptr->rad_wheel = msg->rad_wheel;

        // wheel_data_ptr->left_rpm = msg->left_rpm / 60.0 * 2 * M_PI * wheel_radius_;
        // wheel_data_ptr->right_rpm = msg->right_rpm / 60.0 * 2 * M_PI * wheel_radius_;

        // RCLCPP_INFO(logger, "wheel ts: %lf, rpm: %f, %f, rad_wheel: %f",
        //         wheel_data_ptr->timestamp, wheel_data_ptr->left_rpm, wheel_data_ptr->right_rpm, wheel_data_ptr->rad_wheel);

        wheel_data_ptr->cov = Eigen::Matrix3d::Identity();   // 0.01 m/s2
        wheel_data_ptr->cov(0, 0) = 0.04;   // 0.04 m/s2
        wheel_data_ptr->cov(1, 1) = 0.01;   // 0.01 m/s
        wheel_data_ptr->cov(2, 2) = 0.01;   // 0.01 m/s

        curr_wheel_ptr_ = wheel_data_ptr;
        if (eskf_ptr_->CorrectWheel(*curr_wheel_ptr_)) {
            nav_msgs::msg::Odometry pose_odometry;
            pose_odometry.header.stamp = get_ros_time(curr_wheel_ptr_->timestamp);
            pose_odometry.header.frame_id = "Odom";
            Eigen::Matrix4d imu_pose = eskf_ptr_->GetPose();
            Eigen::Matrix3d R = imu_pose.block<3, 3>(0, 0);
            Eigen::Vector3d euler = Rotation2EulerAngles(R);
            wheel_posi_.x() += eskf_ptr_->GetDl() * std::cos(euler(0));
            wheel_posi_.y() += eskf_ptr_->GetDl() * std::sin(euler(0));
            if (fabs(euler(1)) > kDegree2Radian)
            {
                wheel_posi_.z() += eskf_ptr_->GetDl() * std::sin(-euler(1));
            }
            imu_pose.block<3, 1>(0, 3) = wheel_posi_;
            Eigen::Matrix4d body_pose = extrinT_Imu2Body_ * imu_pose * extrinT_Imu2Body_.inverse();
            Eigen::Quaterniond quat_eig(R);
            geometry_msgs::msg::Quaternion quat_msg = tf2::toMsg(quat_eig);
            pose_odometry.pose.pose.position.x = body_pose(0, 3);
            pose_odometry.pose.pose.position.y = body_pose(1, 3);
            pose_odometry.pose.pose.position.z = body_pose(2, 3);
            pose_odometry.pose.pose.orientation = quat_msg;
            //velocity
            double spd = eskf_ptr_->GetSpeed();
            Eigen::Vector3d vel = R * Eigen::Vector3d(spd, 0.0, 0.0);
            pose_odometry.twist.twist.linear.x = vel.x();
            pose_odometry.twist.twist.linear.y = vel.y();
            pose_odometry.twist.twist.linear.z = vel.z();
            pose_odometry.twist.covariance[0] = spd;
            odom_pub_->publish(pose_odometry);
        }

        if (eskf_ptr2_->CorrectWheel2(*curr_wheel_ptr_)) {
            nav_msgs::msg::Odometry pose_odometry;
            pose_odometry.header.stamp = get_ros_time(curr_wheel_ptr_->timestamp);
            pose_odometry.header.frame_id = "Odom";
            Eigen::Matrix4d imu_pose = eskf_ptr2_->GetPose();
            Eigen::Matrix3d R = imu_pose.block<3, 3>(0, 0);
            Eigen::Vector3d euler = Rotation2EulerAngles(R);
            wheel_posi2_.x() += eskf_ptr2_->GetDl() * std::cos(euler(0));
            wheel_posi2_.y() += eskf_ptr2_->GetDl() * std::sin(euler(0));
            if (fabs(euler(1)) > kDegree2Radian)
            {
                wheel_posi2_.z() += eskf_ptr2_->GetDl() * std::sin(-euler(1));
            }
            imu_pose.block<3, 1>(0, 3) = wheel_posi2_;
            Eigen::Matrix4d body_pose = extrinT_Imu2Body_ * imu_pose * extrinT_Imu2Body_.inverse();
            Eigen::Quaterniond quat_eig(R);
            geometry_msgs::msg::Quaternion quat_msg = tf2::toMsg(quat_eig);
            pose_odometry.pose.pose.position.x = body_pose(0, 3);
            pose_odometry.pose.pose.position.y = body_pose(1, 3);
            pose_odometry.pose.pose.position.z = body_pose(2, 3);
            pose_odometry.pose.pose.orientation = quat_msg;
            //velocity
            double spd = eskf_ptr2_->GetSpeed();
            Eigen::Vector3d vel = R * Eigen::Vector3d(spd, 0.0, 0.0);
            pose_odometry.twist.twist.linear.x = vel.x();
            pose_odometry.twist.twist.linear.y = vel.y();
            pose_odometry.twist.twist.linear.z = vel.z();
            pose_odometry.twist.covariance[0] = spd;
            odom_pub2_->publish(pose_odometry);
        }
    }
};

int main(int argc, char **argv)
{
    signal(SIGINT, SigHandle);
    sleep(1);

    /* --------------------- ROS Node ------------------------------ */
    rclcpp::init(argc, argv);
    auto options = rclcpp::NodeOptions();
    auto node = std::make_shared<SmoothOdometry>(options);

    // std::thread run_monitor_thread(&lidar2costmap::Lidar2Costmap::run_monitor_thread, node);
    rclcpp::spin(node->get_node_base_interface());
    rclcpp::shutdown();
    // run_monitor_thread.join();

    return 0;
}



