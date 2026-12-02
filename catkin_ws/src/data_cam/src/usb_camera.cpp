#include "data_cam/usb_camera.hpp"

namespace brainnet {
namespace data {

int UsbCamera::open() {
  cap_usbcam_.open(camera_id());
  if (!cap_usbcam_.isOpened()) {
    RCLCPP_ERROR(this->get_logger(), "Cannot connect usb camera with port");
  }
  bool ret = cap_usbcam_.set(6, cam_fourcc);
  if (!ret) RCLCPP_ERROR(this->get_logger(), "Cannot set usb camera capture mode to YUYV");
  ret = cap_usbcam_.set(5, fps());
  if (!ret) RCLCPP_ERROR(this->get_logger(), "Cannot set usb camera fps");
  ret = cap_usbcam_.set(3, width());
  if (!ret) RCLCPP_ERROR(this->get_logger(), "Cannot set usb camera width");
  ret = cap_usbcam_.set(4, height());
  if (!ret) RCLCPP_ERROR(this->get_logger(), "Cannot set usb camera height");
  RCLCPP_INFO(this->get_logger(), "USB camera open sucessfully %s", camera_id().c_str());

  return 0;
}

void UsbCamera::close() {
  need_close_ = true;
  if (cam_reader_->joinable()) {
    cam_reader_->join();
  }
  cap_usbcam_.release();
  RCLCPP_INFO(this->get_logger(), "Disconnect usb camera with port");
}

int UsbCamera::start() {
  cam_reader_ = std::make_unique<std::thread>(std::bind(&UsbCamera::request_frame, this));
  cam_reader_->detach();
  RCLCPP_INFO(this->get_logger(), "USB camera start capturing");
  return 0;
}

int UsbCamera::get_camera_status() {
  return 0;
}

void UsbCamera::request_frame() {
  while (true) {
    uint32_t start_time = rclcpp::Clock().now().nanoseconds() / 1000000;
    cap_usbcam_.grab();
    uint32_t stop_time = rclcpp::Clock().now().nanoseconds() / 1000000;
    uint32_t duration = stop_time - start_time;
    if (duration < 35) {
      break;
    }
  }

  while (!need_close_) {
    if (!cap_usbcam_.read(temp_image_)) {
      RCLCPP_INFO(this->get_logger(), "Read image from usb camera failed, pass");
    } else {
      RCLCPP_INFO(this->get_logger(), "Read image from usb camera success");
      std::lock_guard<std::mutex> lock(camera_mutex_);
      image_ = temp_image_(cv::Range(this->crop_y0(), this->crop_y0() + this->crop_height()),
                           cv::Range(this->crop_x0(), this->crop_x0() + this->crop_width()));
    }
  }
  RCLCPP_INFO(this->get_logger(), "Stop camera capturing");
}

void UsbCamera::getFrame(cv::Mat& outputFrame) {
  std::lock_guard<std::mutex> lock(camera_mutex_);
  image_.copyTo(outputFrame);
}

}  // namespace data
}  // namespace brainnet
