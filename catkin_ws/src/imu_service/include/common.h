#include <rclcpp/rclcpp.hpp>

#define G_m_s2 (9.801)         // Gravaty const in GuangDong/China

double get_time_sec(const builtin_interfaces::msg::Time &time)
{
    return rclcpp::Time(time).seconds();
}

rclcpp::Time get_ros_time(double timestamp)
{
    int32_t sec = std::floor(timestamp);
    auto nanosec_d = (timestamp - std::floor(timestamp)) * 1e9;
    uint32_t nanosec = nanosec_d;
    return rclcpp::Time(sec, nanosec);
}

template <typename _Type>
void dcm2ang(const Eigen::Matrix<_Type, 3, 3>& R, _Type& psi, _Type& theta, _Type& phi) {
  const _Type ct2 = std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2));
  if (ct2 > 1e-6) {
    psi = std::atan2(R(1, 0), R(0, 0));
    theta = std::asin(-R(2, 0));
    phi = std::atan2(R(2, 1), R(2, 2));
  } else {
    psi = 0;
    theta = std::asin(-R(2, 0));
    phi = std::atan2(-R(1, 2), R(1, 1));
  }
}