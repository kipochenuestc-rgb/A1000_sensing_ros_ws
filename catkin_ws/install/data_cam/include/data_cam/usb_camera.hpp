#ifndef _MODULES_DATA_DATA_CAMERA_USB_CAMERA_HPP
#define _MODULES_DATA_DATA_CAMERA_USB_CAMERA_HPP

#include <functional>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/videoio/registry.hpp>
#include <string>
#include <thread>

#include "data_cam/base_camera.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace brainnet {
namespace data {

class UsbCamera : public BaseCamera {
 public:
  UsbCamera(const std::string& camera_id, const std::string& topic, rclcpp::Node* parent)
      : BaseCamera(camera_id, topic, parent, "bgr4") {
  }
  int open() override;
  void close() override;
  int start() override;
  void getFrame(cv::Mat& outputFrame) override;
  int get_camera_status() override;

 private:
  void request_frame();

  cv::VideoCapture cap_usbcam_;
  cv::Mat temp_image_;
  cv::Mat image_;
  bool need_close_ = false;
  std::unique_ptr<std::thread> cam_reader_;
  mutable std::mutex camera_mutex_;

  const int cam_fourcc = cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V');
};

}  // namespace data
}  // namespace brainnet
#endif  // _MODULES_DATA_DATA_CAMERA_USB_CAMERA_HPP
