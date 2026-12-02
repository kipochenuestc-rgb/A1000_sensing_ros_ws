#include "rclcpp/rclcpp.hpp"
#include "himu_service_node.hpp"
#include <csignal>
#include <cstdio>
#include <memory>

namespace {
volatile std::sig_atomic_t hasco_stop_requested = 0;

// 信号上下文只写标志，不能打印日志、操作 SDK、加锁或调用 ROS 关闭接口。
void HascoSignalHandler(int) { hasco_stop_requested = 1; }
}

int main(int argc, char **argv)
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  struct sigaction action {};
  action.sa_handler = HascoSignalHandler;
  sigemptyset(&action.sa_mask);
  if (sigaction(SIGINT, &action, nullptr) != 0 || sigaction(SIGTERM, &action, nullptr) != 0) {
    std::perror("安装退出信号处理失败");
    return 1;
  }
  // 先让执行器退出并回收采集线程，再关闭 ROS，避免后台线程继续向失效上下文发布。
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  rclcpp::executors::SingleThreadedExecutor executor;
  auto node = std::make_shared<himu::HImuServiceNode>(rclcpp::NodeOptions());
  int result = 0;
  try {
    if (!node->Init()) {
      result = 1;
    } else if (!hasco_stop_requested) {
      auto stop_timer = node->create_wall_timer(std::chrono::milliseconds(100), [&executor]() {
        if (hasco_stop_requested) executor.cancel();
      });
      executor.add_node(node);
      executor.spin();
      executor.remove_node(node);
      stop_timer->cancel();
    }
  } catch (const std::exception &error) {
    std::fprintf(stderr, "IMU 执行异常：%s\n", error.what());
    result = 1;
  }
  // Unit 和析构共用一次性清理，连续 Ctrl+C 不会重复进入清理过程。
  node->Unit();
  node.reset();
  rclcpp::shutdown();
  std::puts("IMU 已退出，串口和底盘接收线程已释放。");
  return result;
}
