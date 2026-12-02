#ifndef __ISP_CAMERA_HPP__
#define __ISP_CAMERA_HPP__

#ifdef ENABLE_BSTISP

#include "bst_hwcv_user_api.h"
#include "bst_isp_sdk_api.h"
#include "bst_isp_types.h"
#include "bst_video_common.h"
#include "data_cam/base_camera.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace brainnet {
namespace data {
const static int BUFFER_NUM = 4;

class IspCamera : public BaseCamera {
 public:
  IspCamera(const std::string& camera_id, const std::string& topic, rclcpp::Node* parent,
            const int view_id, bool pub_raw = false)
      : BaseCamera(camera_id, topic, parent, "nv12", pub_raw),
        view_idx_(0), camera_handle_(NULL_HANDLE) {
    switch (view_id) {
      case 0:
        this->view_type_ = bvideo::ISP_VIEW_INVALID;
        break;
      case 1:
        this->view_type_ = bvideo::ISP_VIEW0;
        this->view_idx_ = 0;
        break;
      case 2:
        this->view_type_ = bvideo::ISP_VIEW1;
        this->view_idx_ = 1;
        break;
      case 3:
        this->view_type_ = bvideo::ISP_VIEW0_VIEW1;
        break;
      case 4:
        this->view_type_ = bvideo::ISP_VIEWY;
        this->view_idx_ = 2;
        break;
      case 5:
        this->view_type_ = bvideo::ISP_VIEW0_VIEWY;
        break;
      case 6:
        this->view_type_ = bvideo::ISP_VIEW1_VIEWY;
        break;
      case 7:
        this->view_type_ = bvideo::ISP_VIEW0_VIEW1_VIEWY;
        break;
      default:
        this->view_type_ = bvideo::ISP_VIEW_INVALID;
        RCLCPP_ERROR(this->get_logger(), "Invalid view id: %d", view_id);
        break;
    }
  }
  int open() override;
  void close() override;
  int start() override;
  void getFrame(cv::Mat& outputFrame) override;
  void copyToBuffer(uint8_t* fullBuffer, int index, int width, int height, int wstride,
                    int hstride);
  unsigned int lost_frames_count();
  int get_camera_status() {
    return this->camera_status;
  };

 private:
  void request_frame();
  int check_formats(bvideo::handle_t handle);

  // Node status management
  bool need_close_ = false;

  // Camera resources
  bvideo::handle_t camera_handle_;
  std::unique_ptr<std::thread> cam_reader_;
  mutable std::mutex camera_mutex_;
  bvideo::view_type_t view_type_ = bvideo::ISP_VIEW0;
  int view_idx_ = 0;
  int camera_dma_fds[BUFFER_NUM];

  // Camera configurations
  const static bvideo::handle_t NULL_HANDLE = 0;
  const unsigned int miliseconds_to_wait = 0;
  const unsigned int miliseconds_before_retry = 20;
  const unsigned int failed_frames_threshold = 300;
  const unsigned int lost_frames_report_interval = 30;

  // HWCV resources
  bhwcv::hwcv_buffer_t input_buffer;
  bhwcv::hwcv_buffer_t output_buffer;
  bhwcv::cv_img_rect_t input_img;
  bhwcv::cv_img_rect_t output_img;
  bhwcv::handle_t hwcv_handle;
  bhwcv::scaler_mode_e scaler_mode;

  // Frame cache
  int32_t buffer_size_ = 0;
  std::unique_ptr<uint8_t[]> image_;

  // Camera status, 0 means OK, otherwise as error code.
  int camera_status = 0;

  // Frame pulling thread status
  bool pulling_stopped = false;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_publisher_;
};

}  // namespace data
}  // namespace brainnet

#endif  // ENABLE_BSTISP
#endif  // __ISP_CAMERA_HPP__