      
#ifndef RCLCPP_INFO_HPP_
#define RCLCPP_INFO_HPP_
#include "rclcpp/rclcpp.hpp"
#include <chrono>


struct TimeCheckResult {
  bool triggered;
  long elapsed_ms;
};

#define DT_EVERY_2CALLS(interval_ms)                                                                    \
({                                                                                            \
  static std::chrono::time_point<std::chrono::steady_clock> last_call_time =                  \
      std::chrono::steady_clock::now();                                                       \
  auto now = std::chrono::steady_clock::now();                                                \
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_call_time); \
  long elapsed_ms = elapsed.count();                                                          \
  bool triggered = (elapsed_ms >= interval_ms);                                               \
  last_call_time = now;                                                                       \
  TimeCheckResult{ triggered, elapsed_ms };                                                   \
})


#define LOG_ERROR_DT_EVERY_MS_WITH_FPS(logger,interval_ms, log_format, ...)             \
  ({                                                                              \
    static std::chrono::time_point<std::chrono::steady_clock> last_log_time =     \
        std::chrono::steady_clock::now();                                         \
    static int frame_count = 0;                                                   \
    static std::chrono::time_point<std::chrono::steady_clock> fps_start_time =    \
        std::chrono::steady_clock::now();                                         \
    bool timeout = false;                                                         \
    auto now = std::chrono::system_clock::now();                                  \
    frame_count++;                                                                \
    if (std::chrono::duration_cast<std::chrono::milliseconds>(                    \
            std::chrono::steady_clock::now() - last_log_time).count() >= interval_ms) { \
      last_log_time = std::chrono::steady_clock::now();                           \
      timeout = true;                                                             \
      if (timeout) {                                                              \
        auto now_c = std::chrono::system_clock::to_time_t(now);                   \
        char time_buf[64];                                                        \
        std::strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", std::localtime(&now_c)); \
                                                                                  \
        auto fps_now = std::chrono::steady_clock::now();                          \
        std::chrono::duration<double> fps_duration = fps_now - fps_start_time;    \
        double fps = frame_count / fps_duration.count();                          \
        fps_start_time = fps_now;                                                 \
        frame_count = 0;                                                          \
                                                                                  \
        char log_buf[256];                                                        \
        snprintf(log_buf, sizeof(log_buf), log_format, ##__VA_ARGS__);            \
        RCLCPP_ERROR(logger, "[%s]: %s [FPS: %.2f]\n", time_buf, log_buf, fps);    \
      }                                                                           \
    }                                                                             \
    timeout;                                                                      \
  })         \

  
#define DT_EVERY_MS(interval_ms, ...)                                              \
  ({                                                                               \
    static std::chrono::time_point<std::chrono::steady_clock> last_log_time =      \
        std::chrono::steady_clock::now() - std::chrono::milliseconds(interval_ms); \
    bool timeout = false;                                                          \
    if (std::chrono::duration_cast<std::chrono::milliseconds>(                     \
            std::chrono::steady_clock::now() - last_log_time)                      \
            .count() >= interval_ms)                                               \
    {                                                                              \
      last_log_time = std::chrono::steady_clock::now();                            \
      timeout = true;                                                              \
    }                                                                              \
    timeout;                                                                       \
  })                                                                               \

#define LOG_DT_EVERY_MS_WITH_FPS(logger,interval_ms, log_format, ...)             \
  ({                                                                              \
    static std::chrono::time_point<std::chrono::steady_clock> last_log_time =     \
        std::chrono::steady_clock::now();                                         \
    static int frame_count = 0;                                                   \
    static std::chrono::time_point<std::chrono::steady_clock> fps_start_time =    \
        std::chrono::steady_clock::now();                                         \
    bool timeout = false;                                                         \
    auto now = std::chrono::system_clock::now();                                  \
    frame_count++;                                                                \
    if (std::chrono::duration_cast<std::chrono::milliseconds>(                    \
            std::chrono::steady_clock::now() - last_log_time).count() >= interval_ms) { \
      last_log_time = std::chrono::steady_clock::now();                           \
      timeout = true;                                                             \
      if (timeout) {                                                              \
        auto now_c = std::chrono::system_clock::to_time_t(now);                   \
        char time_buf[64];                                                        \
        std::strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", std::localtime(&now_c)); \
                                                                                  \
        auto fps_now = std::chrono::steady_clock::now();                          \
        std::chrono::duration<double> fps_duration = fps_now - fps_start_time;    \
        double fps = frame_count / fps_duration.count();                          \
        fps_start_time = fps_now;                                                 \
        frame_count = 0;                                                          \
                                                                                  \
        char log_buf[256];                                                        \
        snprintf(log_buf, sizeof(log_buf), log_format, ##__VA_ARGS__);            \
        RCLCPP_INFO(logger, "[%s]: %s [FPS: %.2f]\n", time_buf, log_buf, fps);    \
      }                                                                           \
    }                                                                             \
    timeout;                                                                      \
  })                                                                              \

#define RCLCPP_INFO_EVERY_MS(logger, interval_ms, format, ...) \
  ({                                                           \
    static std::chrono::time_point<std::chrono::steady_clock> last_log_time = \
        std::chrono::steady_clock::now();                      \
    bool should_log = false;                                   \
    if (std::chrono::duration_cast<std::chrono::milliseconds>( \
            std::chrono::steady_clock::now() - last_log_time).count() >= interval_ms) { \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__);              \
      last_log_time = std::chrono::steady_clock::now();        \
      should_log = true;                                       \
    }                                                          \
    should_log;                                                \
  })                                                           \

#define RCLCPP_ERROR_EVERY_MS(logger, interval_ms, format, ...) \
  ({                                                            \
    static std::chrono::time_point<std::chrono::steady_clock> last_log_time = \
        std::chrono::steady_clock::now();                       \
    bool should_log = false;                                    \
    if (std::chrono::duration_cast<std::chrono::milliseconds>(  \
            std::chrono::steady_clock::now() - last_log_time).count() >= interval_ms) { \
      RCLCPP_ERROR(logger, format, ##__VA_ARGS__);              \
      last_log_time = std::chrono::steady_clock::now();         \
      should_log = true;                                        \
    }                                                           \
    should_log;                                                 \
  })                                                            \

#define RCLCPP_ERROR_EVERY_N(logger, n, format, ...) \
  ({                                                 \
    static int call_count = 0;                       \
    bool should_log = false;                         \
    call_count++;                                    \
    if ((call_count % n) == 0)                       \
    {                                                \
      RCLCPP_ERROR(logger, format, ##__VA_ARGS__);   \
      call_count = 0;                                \
      should_log = true;                             \
    }                                                \
    should_log;                                      \
  })                                                 \

#define RCLCPP_INFO_EVERY_N(logger, n, format, ...)  \
  ({                                                 \
    static int call_count = 0;                       \
    bool should_log = false;                         \
    call_count++;                                    \
    if ((call_count % n) == 0) {                     \
      RCLCPP_INFO(logger, format, ##__VA_ARGS__);    \
      call_count = 0;                                \
      should_log = true;                             \
    }                                                \
    should_log;                                      \
  })                                                 \

#endif  // RCLCPP_INFO_HPP_

    