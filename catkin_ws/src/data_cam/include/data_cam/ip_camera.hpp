#ifndef BRAINNODE_ROS2_IP_CAMERA_HPP
#define BRAINNODE_ROS2_IP_CAMERA_HPP

#include <functional>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/videoio/registry.hpp>
#include <string>
#include <thread>

#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

extern "C" {
#include "libavcodec/avcodec.h"
#include "libavformat/avformat.h"
#include "libavutil/avutil.h"
#include "libswscale/swscale.h"
}

#include "data_cam/base_camera.hpp"

namespace brainnet {
namespace data {

class IpCamera : public BaseCamera {
 public:
  IpCamera(const std::string& camera_id, const std::string& topic, rclcpp::Node* parent)
      : BaseCamera(camera_id, topic, parent, "bgr4") {
  }
  int open() override;
  void close() override;
  int start() override;
  void getFrame(cv::Mat& outputFrame) override;
  int get_camera_status() override;

 private:
  void request_frame();
  int decode_packet(AVPacket* pPacket, AVCodecContext* pCodecContext, AVFrame* pFrame);
  void avframeToCvmat(const AVFrame* frame, cv::Mat& img);

  cv::Mat temp_image_;
  cv::Mat image_;
  std::unique_ptr<std::thread> cam_reader_;

  AVFormatContext* format_ctx = NULL;
  AVDictionary* options = NULL;
  AVCodec* codec = NULL;
  AVCodecContext* codec_ctx = NULL;
  AVCodecParameters* codec_parameters = NULL;
  AVPacket* packet = NULL;
  AVFrame* frame = NULL;
  int video_stream_index = -1;
  bool first_packet = true;
  mutable std::mutex ip_cam_mutex;
};

}  // namespace data
}  // namespace brainnet

#endif  // BRAINNODE_ROS2_IP_CAMERA_HPP
