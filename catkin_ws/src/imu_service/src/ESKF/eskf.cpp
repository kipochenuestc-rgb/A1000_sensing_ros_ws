//
// Created by meng on 2021/2/19.
//
#include "ESKF/eskf.h"
#include "ESKF/gps_tool.h"
#include "ESKF/common_tool.h"

MovingAverageFilter speed_filter_(5); // 5点移动平均

ErrorStateKalmanFilter::ErrorStateKalmanFilter(double earth_rotation_speed)
{
    earth_rotation_speed_ = earth_rotation_speed;
    g_ = Eigen::Vector3d(0.0, 0.0, -G_m_s2);
    Dl_ = 0.0;
    // SetCovarianceP(config_parameters_.position_error_prior_std_,
    //                config_parameters_.velocity_error_prior_std_,
    //                config_parameters_.rotation_error_prior_std_,
    //                config_parameters_.gyro_bias_error_prior_std_,
    //                config_parameters_.accelerometer_bias_error_prior_std_);

    // SetCovarianceR(config_parameters_.gps_position_x_std_,
    //                config_parameters_.gps_position_y_std_,
    //                config_parameters_.gps_position_z_std_);

    // SetCovarianceQ(config_parameters_.gyro_noise_std_, config_parameters_.accelerometer_noise_std_);

    X_.setZero();
    F_.setZero();
    C_.setIdentity();
    G_.block<3, 3>(INDEX_MEASUREMENT_POSI, INDEX_MEASUREMENT_POSI) = Eigen::Matrix3d::Identity();
    H_.setZero();
}

void ErrorStateKalmanFilter::SetChassisParam(const double l, const double b) {
    arkermann_l_ = l;
    arkermann_b_ = b;
}

void ErrorStateKalmanFilter::SetCovarianceQ(double gyro_noise, double accel_noise) {
    Q_.setZero();
    Q_.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * gyro_noise * gyro_noise;
    Q_.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * accel_noise * accel_noise;
}

void ErrorStateKalmanFilter::SetCovarianceR(double position_x_std, double position_y_std, double position_z_std) {
    R_.setZero();
    R_(0, 0) = position_x_std * position_x_std;
    R_(1, 1) = position_y_std * position_y_std;
    R_(2, 2) = position_z_std * position_z_std;
}

void ErrorStateKalmanFilter::SetCovarianceP(double posi_noise, double velocity_noise, double ori_noise,
                                            double gyro_bias_noise, double accel_bias_noise) {
    P_.setZero();
    P_.block<3, 3>(INDEX_STATE_POSI, INDEX_STATE_POSI) = Eigen::Matrix3d::Identity() * posi_noise * posi_noise;
    P_.block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_VEL) = Eigen::Matrix3d::Identity() * velocity_noise * velocity_noise;
    P_.block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_ORI) = Eigen::Matrix3d::Identity() * ori_noise * ori_noise;
    P_.block<3, 3>(INDEX_STATE_GYRO_BIAS, INDEX_STATE_GYRO_BIAS) =
            Eigen::Matrix3d::Identity() * gyro_bias_noise * gyro_bias_noise;
    P_.block<3, 3>(INDEX_STATE_ACC_BIAS, INDEX_STATE_ACC_BIAS) =
            Eigen::Matrix3d::Identity() * accel_bias_noise * accel_bias_noise;
}

bool ErrorStateKalmanFilter::Init(const IMUData &curr_imu_data) {
    // velocity_ = curr_gps_data.velocity;
    imu_data_buff_.push_back(curr_imu_data);
    if (imu_data_buff_.size() > kImuDataBufferLength) {
        imu_data_buff_.pop_front();
    } else {
        return false;
    }

    Eigen::Vector3d avg_acc, avg_gyr;
    ComputeInitRotationFromImuData(&init_R_, &avg_acc, &avg_gyr);
    Eigen::Quaterniond Q_init = Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitZ()) *
                                Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitX());

    pose_.block<3, 3>(0, 0) = Q_init.toRotationMatrix();
    pose_.block<3, 1>(0, 3) = curr_gps_data_.ned;

    std::cout << "init pose: " << pose_.transpose() << std::endl;

    std::cout << "init P: " << P_.block<9, 9>(0, 0).transpose() << std::endl;

    imu_data_buff_.clear();
    imu_data_buff_.push_back(curr_imu_data);

    Initialized_ = true;
    return true;
}

bool ErrorStateKalmanFilter::Init(const WHEELData &curr_wheel_data, const IMUData &curr_imu_data) {
    imu_data_buff_.push_back(curr_imu_data);
    if (imu_data_buff_.size() > kImuDataBufferLength) {
        imu_data_buff_.pop_front();
    } else {
        return false;
    }

    
    Eigen::Vector3d avg_acc, avg_gyr;
    ComputeInitRotationFromImuData(&init_R_, &avg_acc, &avg_gyr);
    // gyro_bias_ = avg_gyr;
    // accel_bias_ = avg_acc - g_;
    // std::cout << "avg_acc: " << avg_acc.transpose() << " avg_gyr: " << avg_gyr.transpose() << std::endl;

    double imu_ts = curr_imu_data.timestamp;
    double wheel_ts = curr_wheel_data.timestamp;
    if (fabs(imu_ts - wheel_ts) > 0.04) {
        RCLCPP_INFO(logger, "imu wheel Init failed, ts: %lf, %lf", imu_ts, wheel_ts);
        return false;
    }

    float left_rpm_spd = curr_wheel_data.left_rpm;
    float right_rpm_spd = curr_wheel_data.right_rpm;
    float mid_spd = (left_rpm_spd + right_rpm_spd) / 2.0;

    velocity_ = Eigen::Vector3d(mid_spd, 0.0, 0.0);

    Eigen::Quaterniond Q_init = Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitZ()) *
                                Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitX());

    pose_.block<3, 3>(0, 0) = Q_init.toRotationMatrix();

    std::cout << "init wheel pose: " << pose_.transpose() << std::endl;
    std::cout << "init speed " << velocity_.transpose() << std::endl;

    pose_stationary_ = pose_;

    imu_data_buff_.clear();
    imu_data_buff_.push_back(curr_imu_data);
    Initialized_ = true;
    curr_wheel_data_ = curr_wheel_data;
    RCLCPP_INFO(logger, "imu wheel Initialized, ts: %lf, %lf, speed: %f", imu_ts, wheel_ts, mid_spd);

    return true;
}

// bool ErrorStateKalmanFilter::Initialize(const IMUData& curr_imu_data) {
//     imu_data_buff_.push_back(curr_imu_data);
//     if (imu_data_buff_.size() < kImuDataBufferLength) {

//         return false;
//     } 

//     velocity_ = Eigen::Vector3d::Zero();

//     Eigen::Quaterniond Q_init = Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitZ()) *
//                                 Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitY()) *
//                                 Eigen::AngleAxisd(0 * kDegree2Radian, Eigen::Vector3d::UnitX());

//     pose_.block<3, 3>(0, 0) = Q_init.toRotationMatrix();
//     imu_data_buff_.clear();
//     imu_data_buff_.push_back(curr_imu_data);
//     Initialized_ = true;
//     std::cout << "IMU initialized, init pose: " << pose_.transpose() << std::endl;

//     return true;

// }

void ErrorStateKalmanFilter::GetFGY(TypeMatrixF &F, TypeMatrixG &G, TypeVectorY &Y) {
    F = Ft_;
    G = G_;
    Y = Y_;
}

bool ErrorStateKalmanFilter::Correct(const GPSData &curr_gps_data) {
    curr_gps_data_ = curr_gps_data;
    if (!Initialized_) {
        return false;
    }

    Y_ = curr_gps_data.ned - pose_.block<3, 1>(0, 3);
    RCLCPP_INFO(logger, "ts: %lf, status %d, curr posi: %f, %f, %f, gps resi: %f, %f, %f",
                curr_gps_data.timestamp, curr_gps_data.status_type, curr_gps_data.ned.x(), curr_gps_data.ned.y(), curr_gps_data.ned.z(), Y_.x(), Y_.y(), Y_.z());


    Eigen::Matrix3d R = std2CovMatrix(curr_gps_data.std);

    K_ = P_ * G_.transpose() * (G_ * P_ * G_.transpose() + C_ * R * C_.transpose()).inverse();

    // std::cout << "---old-P: " << P_.block<9, 9>(0, 0).transpose() << std::endl;

    // std::cout << "------G: " << G_ << std::endl;

    // std::cout << " -----PG: " << (P_ * G_.transpose()).transpose() << std::endl;

    // std::cout << " -------K: " << K_.transpose() << std::endl;

    P_ = (TypeMatrixP::Identity() - K_ * G_) * P_;
    X_ = X_ + K_ * (Y_ - G_ * X_);

    // std::cout << " -------K: " << (K_ * G_).transpose() << std::endl;

    // std::cout << " ----------------------------------------- " << std::endl;

    std::cout << " -------P: " << P_.block<9, 9>(0, 0).transpose() << std::endl;

    EliminateError();

    ResetState();

    return true;
}

bool ErrorStateKalmanFilter::CorrectWheel(const WHEELData& wheel_data) {

    double dt = wheel_data.timestamp - curr_wheel_data_.timestamp;
    if (!Initialized_) {
        curr_wheel_data_ = wheel_data;
        return false;
    }

    if (dt < 0.0001) {
        curr_wheel_data_ = wheel_data;
        return false;
    }

    rclcpp::Clock system_clock;
    rclcpp::Time time_align_start = system_clock.now();
    if (dt > 0.1) {
        RCLCPP_ERROR(logger, "what's wrong: wheel dt gap: %lf !!!", dt);
        curr_wheel_data_ = wheel_data;
        return false;
    }

    float left_rpm_spd = wheel_data.left_rpm;
    float right_rpm_spd = wheel_data.right_rpm;
    float mid_spd = (left_rpm_spd + right_rpm_spd) / 2.0;
    float y_spd = wheel_data.y_spd;

    if (fabs(right_rpm_spd - left_rpm_spd) > 1.2) {
        RCLCPP_INFO(logger, "left-right wheel diff too big: %f, %f", right_rpm_spd, left_rpm_spd);
        if (fabs(right_rpm_spd) < 0.001 || fabs(left_rpm_spd) < 0.001) {
            mid_spd = std::min(left_rpm_spd, right_rpm_spd);
        }
    }

    if (fabs(mid_spd) < 0.04) {
        mid_spd = 0.0;
    }

    speed_record_ = speed_filter_.filter(mid_spd);

    // speed_record_ = mid_spd;
    Eigen::MatrixXd residual;
    Eigen::MatrixXd jacobian;
    Eigen::MatrixXd R;
    mtx_sys_.lock();
    if (fabs(mid_spd) < 0.01) {
        ComputeJacobAndResidualStationary(&jacobian, &residual, &R, curr_wheel_data_, wheel_data);
    }else if (fabs(y_spd) > 0.05) {
        ComputeCrabWalkResidualMobile(&jacobian, &residual, &R, curr_wheel_data_, wheel_data);
    } else {
        ComputeJacobAndResidualMobile(&jacobian, &residual, &R, curr_wheel_data_, wheel_data);
    }

    Dl_ = speed_record_ * dt;
    curr_wheel_data_ = wheel_data;
    auto K = P_ * jacobian.transpose() * (jacobian * P_ * jacobian.transpose() + R).inverse();
    P_ = (TypeMatrixP::Identity() - K * jacobian) * P_;
    X_ = X_ + K * (residual - jacobian * X_);

    EliminateError();
    ResetState();
    mtx_sys_.unlock();

    rclcpp::Time time_align_end = system_clock.now();

    RCLCPP_INFO_EVERY100(logger, "correct wheel time cost: %lf",
                time_align_end.seconds() - time_align_start.seconds());

    if (fabs(mid_spd) < 0.01) {
        is_stationary_ = true;
    } else {
        is_stationary_ = false;
    }

    vel_use_ = pose_.block<3, 3>(0, 0) * Eigen::Vector3d(mid_spd, y_spd, 0.0);
    eig_Dl_ = vel_use_ * dt;
    return true;
}




bool ErrorStateKalmanFilter::Predict(const IMUData &curr_imu_data) {
    imu_delta_t_ = curr_imu_data.timestamp - imu_data_buff_.front().timestamp;
    imu_data_buff_.push_back(curr_imu_data);

    if (imu_delta_t_ > 10.0 || imu_delta_t_ < -10.0) {
        RCLCPP_ERROR(logger, "imu timestamp totally wrong: %lf, skip ", imu_delta_t_);
        imu_data_buff_.pop_front();
        return false;
    }

    if (!Initialized_) {
        RCLCPP_WARN(logger, "!!! imu not initialized: ");
        imu_data_buff_.pop_front();
        return false;
    }

    Eigen::Vector3d w_in = Eigen::Vector3d::Zero();
    if (fabs(imu_delta_t_) > 0.1) {
        RCLCPP_ERROR(logger, "!!! imu gap big: %lf, %lf, %lf",curr_imu_data.timestamp, imu_data_buff_.front().timestamp, imu_delta_t_);
        imu_delta_t_ = 0.01;
        imu_data_buff_.pop_front();
        return false;
    }

    //静止时，往station_imu_data_buff_队列里添加数据
    if (is_stationary_) {
        station_imu_data_buff_.push_back(curr_imu_data);
        if (station_imu_data_buff_.size() > kImuDataBufferLength) {
            station_imu_data_buff_.pop_front();
        }
    } else {
        station_imu_data_buff_.clear();
    }

    if (use_earth_model_) {
        w_in = ComputeNavigationFrameAngularVelocity(); // 时刻 m-1 -> m 地球转动引起的导航系转动角速度
        std::cout << "w_in: " << w_in.transpose() << std::endl;
    }

    mtx_sys_.lock();
    UpdateOdomEstimation(w_in);
    Eigen::Vector3d curr_accel = pose_.block<3, 3>(0, 0) * curr_imu_data.linear_accel;
    // RCLCPP_INFO(logger, "dt: %f, bias: %f, %f, %f",delta_t, accel_bias_.x(), accel_bias_.y(), accel_bias_.z());
    UpdateErrorState(imu_delta_t_, curr_accel, w_in);
    mtx_sys_.unlock();

    imu_data_buff_.pop_front();
    timestamp_ = curr_imu_data.timestamp;

    return true;
}

void ErrorStateKalmanFilter::UpdateErrorState(double t, const Eigen::Vector3d &accel, const Eigen::Vector3d &w_in_n) {
    const auto& curr_imu_data = imu_data_buff_.back();

    Eigen::Matrix3d F_23 = BuildSkewSymmetricMatrix(accel);
    Eigen::Matrix3d F_33 = -BuildSkewSymmetricMatrix(w_in_n);

    F_.block<3, 3>(INDEX_STATE_POSI, INDEX_STATE_VEL) = Eigen::Matrix3d::Identity();
    F_.block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_ORI) = -pose_.block<3, 3>(0, 0) * BuildSkewSymmetricMatrix(ComputeUnbiasAccel(curr_imu_data.linear_accel));
    F_.block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_ORI) = -BuildSkewSymmetricMatrix(ComputeUnbiasGyro(curr_imu_data.angle_velocity));
    F_.block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_ACC_BIAS) = -pose_.block<3, 3>(0, 0);
    F_.block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_GYRO_BIAS) = -Eigen::Matrix3d::Identity();

    B_.block<3, 3>(INDEX_STATE_VEL, 3) = Eigen::Matrix3d::Identity();
    B_.block<3, 3>(INDEX_STATE_ORI, 0) = Eigen::Matrix3d::Identity();

    TypeMatrixF Fk = TypeMatrixF::Identity() + F_ * t;
    TypeMatrixB Bk = B_ * t;

    // 用于可观测性分析
    Ft_ = F_ * t;

    X_ = Fk * X_;

    P_ = Fk * P_ * Fk.transpose() + Bk * Q_ * Bk.transpose();
}

void ErrorStateKalmanFilter::UpdateOdomEstimation(const Eigen::Vector3d &w_in) {
    const auto &last_imu_data = imu_data_buff_.at(0);
    const auto &curr_imu_data = imu_data_buff_.at(1);
    const double delta_t = curr_imu_data.timestamp - last_imu_data.timestamp;

    Eigen::Vector3d delta_rotation = ComputeDeltaRotation(last_imu_data, curr_imu_data);

    const Eigen::Vector3d phi_in = w_in * imu_delta_t_;
    const Eigen::AngleAxisd angle_axisd(phi_in.norm(), phi_in.normalized());
    const Eigen::Matrix3d R_nm_nm_1 = angle_axisd.toRotationMatrix().transpose();

    Eigen::Matrix3d curr_R; // R_n_m m时刻的旋转
    Eigen::Matrix3d last_R; // C_n_m_1 m-1时刻的旋转
    ComputeOrientation(delta_rotation, R_nm_nm_1, curr_R, last_R);

    Eigen::Vector3d curr_vel; // 当前时刻导航系下的速度
    Eigen::Vector3d last_vel; // 上一时刻导航系下的速度
    ComputeVelocity(last_R, curr_R, last_imu_data, curr_imu_data, last_vel, curr_vel);
    ComputePosition(last_R, curr_R, last_vel, curr_vel, last_imu_data, curr_imu_data);
}

Eigen::Vector3d ErrorStateKalmanFilter::ComputeDeltaRotation(const IMUData &imu_data_0, const IMUData &imu_data_1) {
    const Eigen::Vector3d &unbias_gyro_0 = ComputeUnbiasGyro(imu_data_0.angle_velocity);
    const Eigen::Vector3d &unbias_gyro_1 = ComputeUnbiasGyro(imu_data_1.angle_velocity);

    Eigen::Vector3d delta_theta = 0.5 * (unbias_gyro_0 + unbias_gyro_1) * imu_delta_t_;

    return delta_theta;
}

Eigen::Vector3d ErrorStateKalmanFilter::ComputeNavigationFrameAngularVelocity() {
    const double latitude = curr_gps_data_.lla.y() * kDegree2Radian;
    const double height = curr_gps_data_.lla.z();

    constexpr double f = 1.0 / 298.257223563; // 椭球扁率

    constexpr double Re = 6378137.0; // 椭圆长半轴
    constexpr double Rp = (1.0 - f) * Re; // 椭圆短半轴
    const double e = std::sqrt(Re * Re - Rp * Rp) / Re; // 椭圆的偏心率

    const double Rn = Re / std::sqrt(1.0 - e * e * std::sin(latitude) * std::sin(latitude)); // 子午圈主曲率半径
    const double Rm = Re * (1.0 - e * e)
                      / std::pow(1.0 - e * e * std::sin(latitude) * std::sin(latitude), 3.0 / 2.0); // 卯酉圈主曲率半径

    // 由于载体在地球表面运动造成的导航系姿态变化。在导航系下表示
    Eigen::Vector3d w_en_n;
    w_en_n << velocity_[1] / (Rm + height), -velocity_[0] / (Rn + height),
            -velocity_[1] / (Rn + height) * std::tan(latitude);

    Eigen::Vector3d w_ie_n;
    w_ie_n << earth_rotation_speed_ * std::cos(latitude), 0.0, -earth_rotation_speed_ * std::sin(latitude);

    Eigen::Vector3d w_in_n = w_en_n + w_ie_n;

    return w_in_n;
}

void ErrorStateKalmanFilter::ComputeOrientation(const Eigen::Vector3d &angular_delta,
                                                const Eigen::Matrix3d &R_nm_nm_1,
                                                Eigen::Matrix3d &curr_R,
                                                Eigen::Matrix3d &last_R) {
    Eigen::AngleAxisd angle_axisd(angular_delta.norm(), angular_delta.normalized());

    last_R = pose_.block<3, 3>(0, 0);
    curr_R = R_nm_nm_1.transpose() * pose_.block<3, 3>(0, 0) * angle_axisd.toRotationMatrix();
    pose_.block<3, 3>(0, 0) = curr_R;
}

void ErrorStateKalmanFilter::ComputeVelocity(const Eigen::Matrix3d &R_0, const Eigen::Matrix3d &R_1,
                                             const IMUData &imu_data_0, const IMUData &imu_data_1,
                                             Eigen::Vector3d &last_vel, Eigen::Vector3d &curr_vel) {
    Eigen::Vector3d unbias_accel_0 = R_0 * ComputeUnbiasAccel(imu_data_0.linear_accel) - g_;
    Eigen::Vector3d unbias_accel_1 = R_1 * ComputeUnbiasAccel(imu_data_1.linear_accel) - g_;

    last_vel = velocity_;

    // 中值积分
    velocity_ += imu_delta_t_ * 0.5 * (unbias_accel_0 + unbias_accel_1);
    curr_vel = velocity_;
}

Eigen::Vector3d ErrorStateKalmanFilter::ComputeUnbiasAccel(const Eigen::Vector3d &accel) {
    return accel - accel_bias_;
}

Eigen::Vector3d ErrorStateKalmanFilter::ComputeUnbiasGyro(const Eigen::Vector3d &gyro) {
    return gyro - gyro_bias_;
}

void ErrorStateKalmanFilter::ComputePosition(const Eigen::Matrix3d &R_0, const Eigen::Matrix3d &R_1,
                                             const Eigen::Vector3d &last_vel, const Eigen::Vector3d &curr_vel,
                                             const IMUData &imu_data_0, const IMUData &imu_data_1) {
    Eigen::Vector3d unbias_accel_0 = R_0 * ComputeUnbiasAccel(imu_data_0.linear_accel) - g_;
    Eigen::Vector3d unbias_accel_1 = R_1 * ComputeUnbiasAccel(imu_data_1.linear_accel) - g_;

    pose_.block<3, 1>(0, 3) += 0.5 * imu_delta_t_ * (curr_vel + last_vel) +
                               0.25 * (unbias_accel_0 + unbias_accel_1) * imu_delta_t_ * imu_delta_t_;
}

void ErrorStateKalmanFilter::ResetState() {
    X_.setZero();
}

void ErrorStateKalmanFilter::EliminateError() {

    pose_.block<3, 1>(0, 3) = pose_.block<3, 1>(0, 3) + X_.block<3, 1>(INDEX_STATE_POSI, 0);

    velocity_ = velocity_ + X_.block<3, 1>(INDEX_STATE_VEL, 0);
    // Eigen::Matrix3d C_nn = SO3Exp(-X_.block<3, 1>(INDEX_STATE_ORI, 0));
    // pose_.block<3, 3>(0, 0) = C_nn * pose_.block<3, 3>(0, 0);

    pose_.block<3, 3>(0, 0) = pose_.block<3, 3>(0, 0) * SO3Exp(X_.block<3, 1>(INDEX_STATE_ORI, 0));

    gyro_bias_ = gyro_bias_ + X_.block<3, 1>(INDEX_STATE_GYRO_BIAS, 0);
    accel_bias_ = accel_bias_ + X_.block<3, 1>(INDEX_STATE_ACC_BIAS, 0);

    // RCLCPP_INFO_EVERY50(logger, "ba: %lf, %lf, %lf, bg: %lf, %lf, %lf",
    //             accel_bias_.x(), accel_bias_.y(), accel_bias_.z(), gyro_bias_.x(), gyro_bias_.y(), gyro_bias_.z());

    if (!is_stationary_) {
        pose_stationary_ = pose_;
    }
}

Eigen::Matrix4d ErrorStateKalmanFilter::GetPose() const {
    return pose_;
}


void ErrorStateKalmanFilter::SetUse_earth_model_flag(bool flag) {
    use_earth_model_ = flag;
}

bool ErrorStateKalmanFilter::IsInitialized() const {
    return Initialized_;
}

void ErrorStateKalmanFilter::ComputeJacobAndResidualStationary(Eigen::MatrixXd* jacobian,
                                       Eigen::MatrixXd* residual,
                                       Eigen::MatrixXd* R,
                                       const WHEELData& last_wheel,
                                       const WHEELData& curr_wheel) {
    // double dt = curr_wheel.timestamp - last_wheel.timestamp;                               

    Eigen::Vector3d p_stationary = pose_stationary_.block<3, 1>(0, 3);
    Eigen::Matrix3d R_stationary = pose_stationary_.block<3, 3>(0, 0);
    Eigen::Matrix3d R_pred = pose_.block<3, 3>(0, 0);
    Eigen::Vector3d pos_resi = p_stationary - pose_.block<3, 1>(0, 3);
    Eigen::Vector3d vel_resi = Eigen::Vector3d::Zero() - velocity_;
    // auto station_ori = Rotation2EulerAngles(R_stationary);
    // auto predict_ori = Rotation2EulerAngles(pose_.block<3, 3>(0, 0));
    Eigen::Matrix3d R_error = R_stationary * R_pred.transpose();
    Eigen::AngleAxisd angle_axis(R_error);
    Eigen::Vector3d ori_resi = angle_axis.angle() * angle_axis.axis();

    Eigen::Vector3d mean_gyr;
    if (ApplyZUPT(mean_gyr)) {
        jacobian->resize(12, 15);
        residual->resize(12, 1);
        R->resize(12, 12);

        //用平均gyro来优化bg
        // RCLCPP_INFO(logger, "enter zupt: %lf, mean_gry: %lf, %lf, %lf,   cur_bias: %lf, %lf, %lf",
        // curr_wheel.timestamp, mean_gyr.x(), mean_gyr.y(), mean_gyr.z(), gyro_bias_.x(), gyro_bias_.y(), gyro_bias_.z());
        Eigen::Vector3d bg_resi = mean_gyr - gyro_bias_;
        *residual << pos_resi, vel_resi, ori_resi, bg_resi;
        jacobian->setZero();
        jacobian->block<3, 3>(INDEX_STATE_POSI, INDEX_STATE_POSI) = Eigen::Matrix3d::Identity();
        jacobian->block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_VEL) = Eigen::Matrix3d::Identity();
        jacobian->block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_ORI) = Eigen::Matrix3d::Identity();
        jacobian->block<3, 3>(INDEX_STATE_GYRO_BIAS, INDEX_STATE_GYRO_BIAS) = Eigen::Matrix3d::Identity();

        *R = Eigen::Matrix<double, 12, 12>::Identity();
        R->block<3, 3>(INDEX_STATE_POSI, INDEX_STATE_POSI) *= 0.0001;
        R->block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_VEL) *= 0.0001;
        R->block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_ORI) *= 0.01;
        R->block<3, 3>(INDEX_STATE_GYRO_BIAS, INDEX_STATE_GYRO_BIAS) *= 0.0000001;
    } else {
        jacobian->resize(9, 15);
        residual->resize(9, 1);
        R->resize(9, 9);  

        //直接限死姿态
        *residual << pos_resi, vel_resi, ori_resi;
        jacobian->setZero();
        jacobian->block<3, 3>(INDEX_STATE_POSI, INDEX_STATE_POSI) = Eigen::Matrix3d::Identity();
        jacobian->block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_VEL) = Eigen::Matrix3d::Identity();
        jacobian->block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_ORI) = Eigen::Matrix3d::Identity();

        *R = Eigen::Matrix<double, 9, 9>::Identity();
        R->block<3, 3>(INDEX_STATE_POSI, INDEX_STATE_POSI) *= 0.0001;
        R->block<3, 3>(INDEX_STATE_VEL, INDEX_STATE_VEL) *= 0.0001;
        R->block<3, 3>(INDEX_STATE_ORI, INDEX_STATE_ORI) *= 0.01;
    }
    walk_type_ = 1;
}

void ErrorStateKalmanFilter::ComputeJacobAndResidualMobile(Eigen::MatrixXd* jacobian,
                                   Eigen::MatrixXd* residual,
                                   Eigen::MatrixXd* R,
                                   const WHEELData& last_wheel,
                                   const WHEELData& curr_wheel) {
    double dt = curr_wheel.timestamp - last_wheel.timestamp;
    jacobian->resize(3, 15);
    residual->resize(3, 1);
    R->resize(3, 3);

    float vl = curr_wheel.left_rpm;
    float vr = curr_wheel.right_rpm;
    float mid_spd = (vl + vr) / 2.0;

    const Eigen::Matrix3d& R_body_to_navi = pose_.block<3, 3>(0, 0);

    auto motion_res = calculateAckermanMotion(vr, vl, curr_wheel.rad_wheel, arkermann_b_,arkermann_l_, dt);
    double center_spd = std::get<0>(motion_res);
    double d_theta = std::get<1>(motion_res);
    wheel_theta_ += d_theta;

    // Eigen::Vector3d speed_in_body(x_spd, y_spd, 0.0);
    Eigen::Vector3d speed_in_body(center_spd, 0.0, 0.0);
    Eigen::Vector3d speed_predict = R_body_to_navi.transpose() * velocity_;
    Eigen::Vector3d spd_resi = speed_in_body - speed_predict;
    *residual << spd_resi;
    jacobian->setZero();
    jacobian->block<3, 3>(0, 3) = R_body_to_navi.transpose();
    jacobian->block<3, 3>(0, 6) = GetSkewMatrix(speed_predict);
    *R =  curr_wheel.cov;

    speed_record_ = center_spd;
    walk_type_ = 1;
    // RCLCPP_INFO(logger, "rad_wheel: %lf, d_theta: %lf, wheel-theta: %lf",curr_wheel.rad_wheel, d_theta, wheel_theta_);
        
    // RCLCPP_INFO_EVERY50(logger, "mobile ts: %lf, dt: %f, rpm: %f, %f",
    //             curr_wheel.timestamp, dt, curr_wheel.left_rpm, curr_wheel.right_rpm);
}

void ErrorStateKalmanFilter::ComputeCrabWalkResidualMobile(Eigen::MatrixXd* jacobian,
                                   Eigen::MatrixXd* residual,
                                   Eigen::MatrixXd* R,
                                   const WHEELData& last_wheel,
                                   const WHEELData& curr_wheel) {
    double dt = curr_wheel.timestamp - last_wheel.timestamp;
    jacobian->resize(3, 15);
    residual->resize(3, 1);
    R->resize(3, 3);

    float vl = curr_wheel.left_rpm;
    float vr = curr_wheel.right_rpm;
    float mid_spd = (vl + vr) / 2.0;
    float y_spd = curr_wheel.y_spd;
    const Eigen::Matrix3d& R_body_to_navi = pose_.block<3, 3>(0, 0);

    Eigen::Vector3d speed_in_body(mid_spd, y_spd, 0.0);
    Eigen::Vector3d speed_predict = R_body_to_navi.transpose() * velocity_;
    Eigen::Vector3d spd_resi = speed_in_body - speed_predict;
    *residual << spd_resi;
    jacobian->setZero();
    jacobian->block<3, 3>(0, 3) = R_body_to_navi.transpose();
    jacobian->block<3, 3>(0, 6) = GetSkewMatrix(speed_predict);
    *R =  curr_wheel.cov;

    walk_type_ = 2;
}


bool ErrorStateKalmanFilter::ComputeInitRotationFromImuData(Eigen::Matrix3d* G_R_I, Eigen::Vector3d* avg_acc, Eigen::Vector3d* avg_gyr) {
    Eigen::Vector3d sum_acc(0., 0., 0.), sum_gyr(0., 0., 0.);

    for (const auto& imu_data : imu_data_buff_) {
        sum_acc += imu_data.linear_accel;
        sum_gyr += imu_data.angle_velocity;
    }
    const Eigen::Vector3d mean_acc = sum_acc / (double)imu_data_buff_.size();
    const Eigen::Vector3d mean_gyr = sum_gyr / (double)imu_data_buff_.size();

    // std::cout << "calc mean acc: " << mean_acc.transpose() << std::endl;
    *avg_acc = mean_acc;
    *avg_gyr = mean_gyr;

    Eigen::Vector3d sum_err2(0., 0., 0.);
    for (const auto& imu_data : imu_data_buff_) {
        sum_err2 += (imu_data.linear_accel - mean_acc).cwiseAbs2();
    }
    const Eigen::Vector3d std_acc = (sum_err2 / (double)imu_data_buff_.size()).cwiseSqrt();

    if (std_acc.maxCoeff() > kAccStdLimit) {
        std::cout << "[ComputeG_R_IFromImuData]: Too big acc std: " << std_acc.transpose() << std::endl;
        return false;
    }

    // // Calculate initial pitch angle
    // // pitch = atan2(-ax, sqrt(ay*ay + az*az))
    // double pitch = std::atan2(-mean_acc.x(), std::sqrt(mean_acc.y() * mean_acc.y() + mean_acc.z() * mean_acc.z()));
    // double roll = std::atan2(mean_acc.y(), mean_acc.z());

    // std::cout << "Initial Pitch: " << pitch << " rad (" << pitch * 180.0 / M_PI << " deg)" << std::endl;
    // std::cout << "Initial Roll: " << roll << " rad (" << roll * 180.0 / M_PI << " deg)" << std::endl;

    // if (G_R_I != nullptr) {
    //     // Construct rotation matrix from roll, pitch (yaw=0)
    //     Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
    //     Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
    //     Eigen::AngleAxisd yawAngle(0.0, Eigen::Vector3d::UnitZ());

    //     Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
    //     *G_R_I = q.toRotationMatrix();
    // }

    return true;
}

void ErrorStateKalmanFilter::calc_double_ackerman_angle(double delta_in_angle, float b, float l,
                                                         double& delta_c_angle, double& delta_out_angle) {    
    double half_l = l * 0.5;
    // 计算内侧轮转角的正切值
    double tan_delta_i = std::tan(delta_in_angle);
    
    // 计算外侧轮转角
    double numerator_o = half_l * tan_delta_i;
    double denominator_o = half_l + fabs(b * tan_delta_i);
    
    // 避免除以零错误（实际车辆中转向角通常不会达到90度）
    if (std::abs(denominator_o) < 1e-6) {
        delta_out_angle = (tan_delta_i > 0) ? 90.0 : -90.0;
    } else {
        double tan_delta_o = numerator_o / denominator_o;
        delta_out_angle = std::atan(tan_delta_o);
    }

    // 计算中心轮转角
    double numerator_c = half_l * tan_delta_i;
    double denominator_c = half_l + fabs(0.5 * b * tan_delta_i);
    
    // 避免除以零错误
    if (std::abs(denominator_c) < 1e-6) {
        delta_c_angle = (tan_delta_i > 0) ? 90.0 : -90.0;
    } else {
        double tan_delta_c = numerator_c / denominator_c;
        delta_c_angle = std::atan(tan_delta_c);
    }
}

bool ErrorStateKalmanFilter::CorrectWheel2(const WHEELData& wheel_data) {

    double dt = wheel_data.timestamp - curr_wheel_data_.timestamp;
    if (!Initialized_) {
        curr_wheel_data_ = wheel_data;
        return false;
    }

    if (dt < 0.0001) {
        curr_wheel_data_ = wheel_data;
        return false;
    }

    rclcpp::Clock system_clock;
    rclcpp::Time time_align_start = system_clock.now();
    if (dt > 0.1) {
        RCLCPP_ERROR(logger, "what's wrong: wheel dt gap: %lf !!!", dt);
        curr_wheel_data_ = wheel_data;
        return false;
    }

    float left_rpm_spd = wheel_data.left_rpm;
    float right_rpm_spd = wheel_data.right_rpm;
    float mid_spd = (left_rpm_spd + right_rpm_spd) / 2.0;

    if (fabs(right_rpm_spd - left_rpm_spd) > 0.5) {
        RCLCPP_INFO(logger, "left-right wheel diff too big: %f, %f", right_rpm_spd, left_rpm_spd);
        if (fabs(right_rpm_spd) < 0.05 || fabs(left_rpm_spd) < 0.05) {
            mid_spd = std::min(left_rpm_spd, right_rpm_spd);
        }
    }
    
    if (fabs(mid_spd) < 0.08) {
        mid_spd = 0.0;
    }

    speed_record_ = speed_filter_.filter(mid_spd);
    // Dl_ = speed_record_ * dt;
    Eigen::MatrixXd residual;
    Eigen::MatrixXd jacobian;
    Eigen::MatrixXd R;
    mtx_sys_.lock();
    if (fabs(mid_spd) < 0.01) {
        ComputeJacobAndResidualStationary(&jacobian, &residual, &R, curr_wheel_data_, wheel_data);
    } else {
        ComputeJacobAndResidualMobile2(&jacobian, &residual, &R, curr_wheel_data_, wheel_data);
    }

    Dl_ = speed_record_ * dt;
    curr_wheel_data_ = wheel_data;
    auto K = P_ * jacobian.transpose() * (jacobian * P_ * jacobian.transpose() + R).inverse();
    P_ = (TypeMatrixP::Identity() - K * jacobian) * P_;
    X_ = X_ + K * (residual - jacobian * X_);

    EliminateError();
    ResetState();
    mtx_sys_.unlock();

    rclcpp::Time time_align_end = system_clock.now();

    RCLCPP_INFO_EVERY100(logger, "correct wheel time cost22: %lf",
                time_align_end.seconds() - time_align_start.seconds());

    if (fabs(mid_spd) < 0.01) {
        is_stationary_ = true;
    } else {
        is_stationary_ = false;
    }

    return true;
}

void ErrorStateKalmanFilter::ComputeJacobAndResidualMobile2(Eigen::MatrixXd* jacobian,
                                       Eigen::MatrixXd* residual,
                                       Eigen::MatrixXd* R,
                                       const WHEELData& last_wheel,
                                       const WHEELData& curr_wheel) {
    double dt = curr_wheel.timestamp - last_wheel.timestamp;
    float mid_rad_wheel = (curr_wheel.rad_wheel + last_wheel.rad_wheel) * 0.5;
    double delta_c_angle = 0.0f, delta_o_angle = 0.0f;

    calc_double_ackerman_angle(curr_wheel.rad_wheel, arkermann_b_, arkermann_l_, delta_c_angle, delta_o_angle);
    // RCLCPP_INFO(logger, "in-angle: %f, c-angle: %f, o-angle: %f",curr_wheel.rad_wheel, delta_c_angle, delta_o_angle);

    jacobian->resize(3, 15);
    residual->resize(3, 1);
    R->resize(3, 3);

    float vl = curr_wheel.left_rpm;
    float vr = curr_wheel.right_rpm;
    float mid_spd = (vl + vr) / 2.0;
    
    // curr_wheel.rad_wheel 就是车中心的转角
    // double d_theta = fabs(mid_spd) / arkermann_l_ * std::tan(curr_wheel.rad_wheel) * dt;
    double d_theta = fabs(mid_spd) / arkermann_l_ * std::sin(curr_wheel.rad_wheel) * dt;
    wheel_theta2_ += d_theta;

    const Eigen::Matrix3d& R_body_to_navi = pose_.block<3, 3>(0, 0);
    auto euler =  Rotation2EulerAngles(R_body_to_navi);
    float new_spd = mid_spd * std::cos(delta_c_angle);
    // float new_spd = mid_spd;
    Eigen::Vector3d speed_in_body(new_spd, 0.0, 0.0);
    Eigen::Vector3d speed_predict = R_body_to_navi.transpose() * velocity_;
    Eigen::Vector3d spd_resi = speed_in_body - speed_predict;
    *residual << spd_resi;
    jacobian->setZero();

    jacobian->block<3, 3>(0, 3) = R_body_to_navi.transpose();
    jacobian->block<3, 3>(0, 6) = GetSkewMatrix(speed_predict);
    *R =  curr_wheel.cov;     

    speed_record_ = new_spd;
    // RCLCPP_INFO(logger, "d_theta: %lf imu_theta: %lf, wheel-theta: %lf",d_theta, euler(0), wheel_theta2_);                                
}

std::tuple<double, double> ErrorStateKalmanFilter::calculateAckermanMotion(
    const double v_fr, const double v_fl, double c_angle,
    const double arkenman_b, const double arkerman_l,
    double delta_t) {
    
    double half_l = arkerman_l * 0.5;
    double half_b = arkenman_b * 0.5;
    // 1. 计算前轮速度
    double v_f = (v_fr + v_fl) / 2.0;
    // 2. 后轮中心速度 (假设无滑移
    double v_r = v_f * std::cos(c_angle);
    // 3. 计算中心点旋转半径
    double delta_theta = 0.0;
    if (fabs(c_angle) > 0.002) {
        double R = half_l / std::tan(c_angle);

        // 4. 计算角速度 (rad/s)
        double omega = v_r / R;
        delta_theta = omega * delta_t;
        RCLCPP_INFO(logger, "std::tan(c_angle): %lf, R: %lf, omega: %lf, res: %lf",std::tan(c_angle), R, omega, delta_theta);                                
    }

    // 返回 tuple
    return std::make_tuple(v_r, delta_theta);
}

bool ErrorStateKalmanFilter::ApplyZUPT(Eigen::Vector3d& mean_gyr_out) {
    if (station_imu_data_buff_.size() < kImuDataBufferLength - 1) {
        return false;
    }
    
    Eigen::Vector3d sum_gyr;
    for (const auto& imu_data : station_imu_data_buff_) {
        sum_gyr += imu_data.angle_velocity;
    }
    mean_gyr_out = sum_gyr / (double)station_imu_data_buff_.size();

    return true;
}