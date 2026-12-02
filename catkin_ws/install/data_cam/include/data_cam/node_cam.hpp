#ifndef _MODULES_DATA_DATA_CAMERA_HPP
#define _MODULES_DATA_DATA_CAMERA_HPP

#include "cv_bridge/cv_bridge.h"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

extern "C" {
#include "libavcodec/avcodec.h"
#include "libavformat/avformat.h"
#include "libavutil/avutil.h"
#include "libswscale/swscale.h"
}

#include "data_cam/ip_camera.hpp"
#include "data_cam/isp_camera.hpp"
#include "data_cam/usb_camera.hpp"

namespace brainnet {
namespace data {

using namespace std::chrono;
using namespace std::chrono_literals;

class NodeCamera : public rclcpp::Node {
 public:
  NodeCamera(std::string name, rclcpp::NodeOptions options);
  ~NodeCamera();

 private:
  void camera_publish_callback();

  // Node configuration
  bool global = true;
  int global_width = 0;
  int global_height = 0;

  // Buffers for images
  std::vector<cv::Mat> image_list;
  uint8_t* full_image_buffer;

  // Cameras
  std::vector<std::shared_ptr<BaseCamera>> cameras;

  // Timer & image publishers
  rclcpp::TimerBase::SharedPtr camera_timer;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> publishers;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr global_publisher;

  // Synchronization
  bool should_skip = false;
  builtin_interfaces::msg::Time sync_timestamp;
  rclcpp::Subscription<builtin_interfaces::msg::Time>::SharedPtr timestamp_subscriber;

  // Publisher for diagnostic messages
  // rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_publisher;

  // Statistics & diagnostics
  unsigned long msg_count = 0;
  unsigned long sync_check_count = 0;
  int camera_count = 0;
  double fps_timestamp = 0;
  double last_error_msg_timestamp = 0;
};

}  // namespace data
}  // namespace brainnet
#endif  // _MODULES_DATA_DATA_CAMERA_HPP