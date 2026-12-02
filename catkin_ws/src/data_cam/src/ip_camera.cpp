#include "data_cam/ip_camera.hpp"

namespace brainnet {
namespace data {

#ifdef av_err2str
#undef av_err2str
av_always_inline std::string av_err2string(int errnum) {
  char str[AV_ERROR_MAX_STRING_SIZE];
  return av_make_error_string(str, AV_ERROR_MAX_STRING_SIZE, errnum);
}
#define av_err2str(err) av_err2string(err).c_str()
#endif  // av_err2str

int IpCamera::open() {
  av_log_set_level(AV_LOG_ERROR);
  temp_image_ = cv::Mat(width(), height(), CV_8UC3);
  avformat_network_init();
  av_dict_set(&options, "buffer_size", "0", 0);
  av_dict_set(&options, "rtsp_transport", "tcp", 0);
  av_dict_set(&options, "stimeout", "5000000", 0);
  av_dict_set(&options, "max_delay", "500000", 0);
  av_dict_set(&options, "flags", "low_delay", 0);
  // av_dict_set(&options, "probesize", "32", 0);
  format_ctx = avformat_alloc_context();
  if (avformat_open_input(&format_ctx, camera_id().c_str(), NULL, &options) != 0) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open ip camera with port");
  }
  RCLCPP_INFO(this->get_logger(), "format %s, duration %ld us, bit_rate %ld",
              format_ctx->iformat->name, format_ctx->duration, format_ctx->bit_rate);
  if (avformat_find_stream_info(format_ctx, NULL) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Cannot find stream information");
  }
  // search video stream
  RCLCPP_INFO(this->get_logger(), "nb_stream is %d", format_ctx->nb_streams);
  for (unsigned int i = 0; i < format_ctx->nb_streams; i++) {
    if (format_ctx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO) {
      video_stream_index = i;
      codec_parameters = format_ctx->streams[i]->codecpar;
      RCLCPP_INFO(this->get_logger(), "Video Codec: resolution %d x %d", codec_parameters->width,
                  codec_parameters->height);
      codec = avcodec_find_decoder(codec_parameters->codec_id);
      RCLCPP_INFO(this->get_logger(), "Codec %s ID %d, bit rate %ld", codec->name, codec->id,
                  codec_parameters->bit_rate);
      break;
    }
  }
  RCLCPP_INFO(this->get_logger(), "video_stream_index is %d", video_stream_index);
  if (video_stream_index == -1) {
    RCLCPP_ERROR(this->get_logger(), "Cannot find a video stream");
  }
  codec_ctx = avcodec_alloc_context3(codec);
  if (!codec_ctx) {
    RCLCPP_ERROR(this->get_logger(), "Cannot allocat memory for AVCodecContext");
  }
  if (avcodec_parameters_to_context(codec_ctx, codec_parameters) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Cannot copy codec params to codec context");
  }
  codec_ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
  if (avcodec_open2(codec_ctx, codec, NULL) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Cannot open codec through avcodec_open2");
  }
  frame = av_frame_alloc();
  packet = av_packet_alloc();

  return 0;
}

void IpCamera::close() {
  avformat_close_input(&format_ctx);
  av_packet_free(&packet);
  av_frame_free(&frame);
  avcodec_free_context(&codec_ctx);
  RCLCPP_INFO(this->get_logger(), "Disconnect ip camera with port");
}

int IpCamera::start() {
  cam_reader_ = std::make_unique<std::thread>(std::bind(&IpCamera::request_frame, this));
  cam_reader_->detach();
  return 0;
}

int IpCamera::get_camera_status() {
  return 0;
}

void IpCamera::request_frame() {
  while (true) {
    if (av_read_frame(format_ctx, packet) >= 0) {
      if (packet->stream_index == video_stream_index) {
        int response = decode_packet(packet, codec_ctx, frame);
        if (response >= 0) {
          RCLCPP_INFO(this->get_logger(), "Read image from ip camera success");
          avframeToCvmat(frame, temp_image_);
          {
            std::lock_guard<std::mutex> lock(ip_cam_mutex);
            temp_image_.copyTo(image_);
          }
          av_packet_unref(packet);
        }
        av_packet_unref(packet);
      } else {
        RCLCPP_INFO(this->get_logger(), "packet->stream_index != video_stream_index");
        av_packet_unref(packet);
      }
    }
  }
}

void IpCamera::getFrame(cv::Mat& outputFrame) {
  std::lock_guard<std::mutex> lock(ip_cam_mutex);
  image_.copyTo(outputFrame);
}

int IpCamera::decode_packet(AVPacket* pPacket, AVCodecContext* pCodecContext, AVFrame* pFrame) {
  int response = avcodec_send_packet(pCodecContext, pPacket);
  RCLCPP_INFO(this->get_logger(), "sending one packet into codec");
  if (first_packet == true) {
    while (response != AVERROR(EAGAIN)) {
      response = avcodec_send_packet(pCodecContext, pPacket);
      RCLCPP_INFO(this->get_logger(), "continue sending pakcet until it is full");
    }
    first_packet = false;
  }
  response = avcodec_receive_frame(pCodecContext, pFrame);
  RCLCPP_INFO(this->get_logger(), "receive frame");

  if (response == AVERROR(EAGAIN) || response == AVERROR_EOF) {
    RCLCPP_ERROR(this->get_logger(), "response == AVERROR(EAGAIN) || response == AVERROR_EOF %d",
                 response);
  } else if (response < 0) {
    RCLCPP_INFO(this->get_logger(), "Cannot receiving a frame from the decoder: %s",
                av_err2string(response).c_str());
    return response;
  }

  if (response >= 0) {
    RCLCPP_INFO(this->get_logger(),
                "Frame %d (type=%c, size=%d bytes, format=%d) pts %ld key_frame %d [DTS %d]",
                pCodecContext->frame_number, av_get_picture_type_char(pFrame->pict_type),
                pFrame->pkt_size, pFrame->format, pFrame->pts, pFrame->key_frame,
                pFrame->coded_picture_number);
    RCLCPP_INFO(this->get_logger(), "Decoded packet success");
  }
  return 0;
}

void IpCamera::avframeToCvmat(const AVFrame* frame, cv::Mat& img) {
  RCLCPP_INFO(this->get_logger(), "avframe width %d, height %d", frame->width, frame->height);
  int width = frame->width;
  int height = frame->height;
  int cvLinesizes[1];
  AVPixelFormat pixFormat;
  cvLinesizes[0] = img.step1();
  switch ((AVPixelFormat)frame->format) {
    case AV_PIX_FMT_YUVJ420P:
      pixFormat = AV_PIX_FMT_YUV420P;
      break;
    case AV_PIX_FMT_YUVJ422P:
      pixFormat = AV_PIX_FMT_YUV422P;
      break;
    case AV_PIX_FMT_YUVJ444P:
      pixFormat = AV_PIX_FMT_YUV444P;
      break;
    case AV_PIX_FMT_YUVJ440P:
      pixFormat = AV_PIX_FMT_YUV440P;
      break;
    default:
      pixFormat = (AVPixelFormat)frame->format;
  }
  SwsContext* conversion =
      sws_getContext(width, height, pixFormat, width, height, AVPixelFormat::AV_PIX_FMT_BGR24,
                     SWS_FAST_BILINEAR, NULL, NULL, NULL);
  sws_scale(conversion, frame->data, frame->linesize, 0, height, &img.data, cvLinesizes);
  sws_freeContext(conversion);
  RCLCPP_INFO(this->get_logger(), "avframeToCvmat success");
  return;
}

}  // namespace data
}  // namespace brainnet
