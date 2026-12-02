#include "data_cam/base_camera.hpp"

namespace brainnet {
namespace data {

void BaseCamera::setCrop(unsigned x0, unsigned y0, unsigned width, unsigned height) {
  crop_x0_ = x0;
  crop_y0_ = y0;
  if (width == 0 || width > width_) {
    crop_width_ = width_;
  }
  if (height == 0 || height > height_) {
    crop_height_ = height_;
  }
  RCLCPP_DEBUG(this->get_logger(), "Crop info:%d, %d, %d, %d", crop_x0_, crop_y0_, crop_width_,
               crop_height_);
}

void BaseCamera::setResolution(unsigned width, unsigned height) {
  width_ = width;
  height_ = height;
  if (crop_height_ == 0) {
    crop_height_ = height;
  }
  if (crop_width_ == 0) {
    crop_width_ = width;
  }
  RCLCPP_DEBUG(this->get_logger(), "Resolution:%d, %d", width_, height_);
  RCLCPP_DEBUG(this->get_logger(), "Crop info:%d, %d, %d, %d", crop_x0_, crop_y0_, crop_width_,
               crop_height_);
}

void BaseCamera::setFps(unsigned fps) {
  fps_ = fps;
}

void BaseCamera::setScaler(float scaler) {
  scaler_ = scaler;
  output_width_ = (uint16_t)(width() * scaler);
  output_height_ = (uint16_t)(height() * scaler);
}

void BaseCamera::close() {
  RCLCPP_INFO(this->get_logger(), "Disconnect camera");
}

}  // namespace data
}  // namespace brainnet
