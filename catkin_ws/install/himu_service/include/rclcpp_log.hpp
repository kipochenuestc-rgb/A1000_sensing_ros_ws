// rclcpp_every100_info.hpp
#ifndef RCLCPP_INFO_HPP_
#define RCLCPP_INFO_HPP_
#include "rclcpp/rclcpp.hpp"

#define RCLCPP_INFO_EVERY500(logger, format, ...) \
  do { \
    static int call_count = 0; \
    call_count++; \
    if ((call_count % 500) == 0) { \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__); \
      call_count = 0; \
    } \
  } while (0)

#define RCLCPP_INFO_EVERY100(logger, format, ...) \
  do { \
    static int call_count = 0; \
    call_count++; \
    if ((call_count % 100) == 0) { \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__); \
      call_count = 0; \
    } \
  } while (0)

#define RCLCPP_INFO_EVERY50(logger, format, ...) \
  do { \
    static int call_count1 = 0; \
    call_count1++; \
    if ((call_count1 % 50) == 0) { \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__); \
      call_count1 = 0; \
    } \
  } while (0)

#define RCLCPP_INFO_EVERY20(logger, format, ...) \
  do { \
    static int call_count2 = 0; \
    call_count2++; \
    if ((call_count2 % 20) == 0) { \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__); \
      call_count2 = 0; \
    } \
  } while (0)

#define RCLCPP_INFO_EVERY10(logger, format, ...) \
  do { \
    static int call_count3 = 0; \
    call_count3++; \
    if ((call_count3 % 10) == 0) { \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__); \
      call_count3 = 0; \
    } \
  } while (0)

#endif  // RCLCPP_INFO_HPP_