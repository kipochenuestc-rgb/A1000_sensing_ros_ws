#ifndef BRAINNODE_ROS2_BASE_CAMERA_HPP
#define BRAINNODE_ROS2_BASE_CAMERA_HPP

#include <opencv2/core.hpp>

#include "bst_hwcv_user_api.h"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace brainnet {
namespace data {

class BaseCamera {
 public:
  BaseCamera(const std::string& camera_id, const std::string& topic, rclcpp::Node* parent,
             const std::string& encoding, bool pub_raw = false)
      : camera_id_(camera_id), topic_(topic), parent_(parent), encoding_(encoding), pub_raw_(pub_raw) {};
  void setCrop(unsigned x0, unsigned y0, unsigned width, unsigned height);
  void setResolution(unsigned width, unsigned height);
  void setFps(unsigned fps);
  void setScaler(float scaler);
  virtual int open() = 0;
  virtual void close();
  virtual int start() = 0;
  virtual void getFrame(cv::Mat& outputFrame) = 0;
  virtual int get_camera_status() = 0;

  const std::string& encoding() {
    return encoding_;
  }
  unsigned width() {
    return width_;
  }
  unsigned height() {
    return height_;
  }
  unsigned crop_x0() {
    return crop_x0_;
  };
  unsigned crop_y0() {
    return crop_y0_;
  }
  unsigned crop_width() {
    return crop_width_;
  }
  unsigned crop_height() {
    return crop_height_;
  }
  unsigned fps() {
    return fps_;
  }
  float scaler() {
    return scaler_;
  }
  uint16_t output_width() {
    if (output_width_ == 0) {
      output_width_ = (uint16_t)(width_ * scaler_);
    }
    return output_width_;
  }
  uint16_t output_height() {
    if (output_height_ == 0) {
      output_height_ = (uint16_t)(height_ * scaler_);
    }
    return output_height_;
  }
  const std::string& topic() {
    return topic_;
  }
  const std::string& camera_id() {
    return camera_id_;
  }

  rclcpp::Time get_timestamp() {
    return time_stamp_;
  }

  void set_timestamp() {
    time_stamp_ = rclcpp::Clock().now();
  }

  void set_timestamp(rclcpp::Time timestamp) {
    time_stamp_ = timestamp;
  }

  void reset_timestamp() {
    rclcpp::Time zero_time(0);
    time_stamp_ = zero_time;
  }

  unsigned int lost_frames_count() {
    return this->lost_frames_counter;
  }

  unsigned int lost_frames_count_bump_up() {
    return ++(this->lost_frames_counter);
  }

  void lost_frames_count_reset() {
    this->lost_frames_counter = 0;
  }

  bool is_publish_raw() {
    return pub_raw_;
  }

 protected:
  rclcpp::Logger get_logger() {
    return parent_->get_logger();
  }
  auto get_parent() {
    return parent_;
  }

 private:
  const std::string camera_id_;
  const std::string topic_;
  rclcpp::Node* parent_;
  const std::string encoding_;

  unsigned width_ = 0;
  unsigned height_ = 0;
  unsigned crop_x0_ = 0;
  unsigned crop_y0_ = 0;
  unsigned crop_width_ = 0;
  unsigned crop_height_ = 0;
  unsigned fps_ = 5;
  float scaler_ = 1.0;
  uint16_t output_width_ = 0;
  uint16_t output_height_ = 0;

  rclcpp::Time time_stamp_;

  // Counter for lost frames
  unsigned int lost_frames_counter = 0;
  bool pub_raw_ = false;
};

}  // namespace data
}  // namespace brainnet
#endif  // BRAINNODE_ROS2_BASE_CAMERA_HPP
