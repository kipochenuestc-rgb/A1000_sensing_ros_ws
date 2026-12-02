#include "data_cam/isp_camera.hpp"

#ifdef ENABLE_BSTISP

#include <thread>

#include "bst_hwcv_user_api.h"
#include <builtin_interfaces/msg/time.hpp>
#include <opencv2/core.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <fcntl.h>
#include <sys/stat.h>
 #include <sys/types.h>


#define NV12_LEN(width, height) ((width) * (height) * 3 / 2)

namespace brainnet {
namespace data {

int IspCamera::check_formats(bvideo::handle_t handle) {
  // Logger setup
  auto logger = this->get_logger();
  auto cam_id = camera_id().c_str();

  // Loop all views for best match
  bvideo::view_format_t format;
  for (int i = 0; i < MAX_VIEW_NUM; i++) {
    int ret = isp_get_view_format(handle, i, &format);
    if (ret != bvideo::RET_OK) {
      RCLCPP_ERROR(logger, "Failed to get view format for %d", i);
      return ret;
    }
    auto view_type = (bvideo::view_type_t)(1 << i);

    // Matched?
    std::string matched = "no";
    if (this->view_idx_ == i) {
      this->view_type_ = view_type;
      this->setResolution(format.width, format.height);
      matched = "yes";
    }
    RCLCPP_INFO(logger, "CAM[%s]   VIEW[%d] type: %d, width %d, height %d, matched: %s", cam_id, i,
                view_type, format.width, format.height, matched.c_str());
  }

  return bvideo::RET_OK;
}

int IspCamera::open() {
  // Log setup
  auto logger = this->get_logger();
  auto cam_id = camera_id().c_str();

  // Opening camera
  RCLCPP_INFO(logger, "CAM[%s] opening...", cam_id);
  camera_handle_ = bvideo::isp_open_video(std::stoi(camera_id()), bvideo::ISP_MODE_VIEWS);
  if (NULL_HANDLE == camera_handle_) {
    RCLCPP_ERROR(logger, "CAM[%s] - failed to open camera", cam_id);
    return bvideo::RET_ERR_OPEN_FAIL;
  }
  RCLCPP_INFO(logger, "CAM[%s] - opened", cam_id);

  // Check camera format
  RCLCPP_INFO(logger, "CAM[%s] Checking video format...", cam_id);
  int ret = this->check_formats(camera_handle_);
  if (ret != bvideo::RET_OK) {
    RCLCPP_ERROR(logger, "CAM[%s] - failed to match video format", cam_id);
    return ret;
  }

  this->buffer_size_ = output_width() * output_height() * 3 / 2;

  // Initialize camera
  RCLCPP_INFO(logger, "CAM[%s] video initializing...", cam_id);
  try {
    ret = bvideo::isp_init_video(camera_handle_, this->view_type_, BUFFER_NUM);
    if (ret != bvideo::RET_OK) {
      RCLCPP_ERROR(logger, "CAM[%s] - initialization failed", cam_id);
      bvideo::isp_close_video(camera_handle_);
      return ret;
    }
    RCLCPP_INFO(logger, "CAM[%s] - initialized", cam_id);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "CAM[%s] - ERROR %s", cam_id, e.what());
    bvideo::isp_close_video(camera_handle_);
    return ret;
  }

  RCLCPP_INFO(logger, "CAM[%s] getting view buf...", cam_id);
  for (unsigned int i = 0; i < BUFFER_NUM; i++) {
    camera_dma_fds[i] = bvideo::isp_get_view_buf_fd(camera_handle_, i, this->view_idx_);
    RCLCPP_INFO(logger, "CAM[%s]   camera_buff_fds[%u] = %d", cam_id, i, camera_dma_fds[i]);
  }

  RCLCPP_INFO(logger, "CAM[%s] hwcv scaler initializing...", cam_id);
  ret = bhwcv::bst_hwcv_open(&hwcv_handle);
  if (ret != bvideo::RET_OK) {
    RCLCPP_ERROR(logger, "CAM[%s] - ERROR, Failed to open HWCV devic, ret = %d", cam_id, ret);
    return ret;
  }
  memset(&input_img, 0, sizeof(input_img));
  input_img.height = height();
  input_img.width = width();
  input_img.pixel_format = bhwcv::HWCV_FMT_NV12;
  memset(&output_img, 0, sizeof(output_img));
  output_img.height = output_height();
  output_img.width = output_width();
  output_img.pixel_format = bhwcv::HWCV_FMT_NV12;
  scaler_mode = bhwcv::HWCV_SCALER_POLYPHASE;
  RCLCPP_INFO(logger, "CAM[%s]   model: %d", cam_id, scaler_mode);
  RCLCPP_INFO(logger, "CAM[%s]   height: %d -> %d", cam_id, input_img.height, output_img.height);
  RCLCPP_INFO(logger, "CAM[%s]   width: %d -> %d", cam_id, input_img.width, output_img.width);
  RCLCPP_INFO(logger, "CAM[%s]   format: %d -> %d", cam_id, input_img.pixel_format,
              output_img.pixel_format);
  RCLCPP_INFO(logger, "CAM[%s] - initialized", cam_id);

  // Init the image buffer
  this->image_ = std::make_unique<uint8_t[]>(buffer_size_);
  memset(image_.get(), 0, buffer_size_);

  return 0;
}

int IspCamera::start() {
  // Log setup
  auto logger = this->get_logger();
  auto cam_id = camera_id().c_str();

  // initial isp capture
  RCLCPP_INFO(logger, "CAM[%s] ISP initializing...", cam_id);
  int ret = 0;
  ret = bvideo::isp_start_capture(camera_handle_);
  if (ret != bvideo::RET_OK) {
    RCLCPP_ERROR(logger, "CAM[%s] - faild to start ISP capture, %d", cam_id, ret);
    return ret;
  }
  RCLCPP_INFO(logger, "CAM[%s] - initialized", cam_id);

  // HWCV buffer allocation
  RCLCPP_INFO(logger, "CAM[%s] hwcv buffer allocating...", cam_id);
  memset(&output_buffer, 0, sizeof(bhwcv::hwcv_buffer_t));
  ret = bst_hwcv_request_cv_buffers(hwcv_handle, bhwcv::HWCV_MEM_USER, 1, buffer_size_,
                                    &output_buffer);
  if (ret != bvideo::RET_OK) {
    RCLCPP_ERROR(logger, "CAM[%s]  hwcv allocate buffer failed: %d", cam_id, ret);
    return ret;
  }
  output_buffer.mem_type = bhwcv::HWCV_MEM_USER;
  input_buffer.mem_type = bhwcv::HWCV_MEM_DMA;
  input_buffer.byte_used = NV12_LEN(input_img.width, input_img.height);

  ret = bhwcv::bst_hwcv_import_buf_fds(hwcv_handle, BUFFER_NUM, camera_dma_fds);
  if (ret != bvideo::RET_OK) {
    RCLCPP_ERROR(logger, "CAM[%s]   hwcv import buffer failed: %d", cam_id, ret);
    return ret;
  }
  RCLCPP_INFO(logger, "CAM[%s] - allocated", cam_id);

  if (is_publish_raw()) {
    raw_publisher_ = get_parent()->create_publisher<sensor_msgs::msg::Image>(topic(), rclcpp::SensorDataQoS());
    RCLCPP_INFO(logger, "zhl CAM[%s] - raw_publisher_ 1", cam_id);
  }

  // start request thread
  RCLCPP_INFO(logger, "CAM[%s] start streaming with buffer size: %d", cam_id, buffer_size_);
  cam_reader_ = std::make_unique<std::thread>(std::bind(&IspCamera::request_frame, this));
  cam_reader_->detach();

  return 0;
}

void IspCamera::request_frame() {
  // Log setup
  auto logger = this->get_logger();
  auto cam_id = camera_id().c_str();

  RCLCPP_INFO(logger, "CAM[%s] - pulling frames in background...", cam_id);

  // This loop will never end until been told to
  int ret = 0;
  bvideo::isp_buf_t isp_buf_;
  while (!need_close_) {
    BaseCamera::lost_frames_count_reset();

    // Get a frame.
    while (!need_close_) {
      // Lost too many frames?
      if ((BaseCamera::lost_frames_count() > failed_frames_threshold) &&
          BaseCamera::lost_frames_count() % lost_frames_report_interval == 0) {
        RCLCPP_ERROR(logger, "CAM[%s] - lost more than %d frames: %d", cam_id,
                     BaseCamera::lost_frames_count(), ret);
      }

      // Try to get a frame
      bvideo::handle_t cam_handles[1] = {camera_handle_};
      int buf_flags[1] = {0};
      bvideo::bst_timeval_t timeout;
      timeout.tv_sec = 0;
      timeout.tv_usec = 33 * 1000;
      ret = isp_camera_wait_for_data(cam_handles, buf_flags, 1, &timeout);

      // Timeout..
      if (ret == bvideo::RET_TIMEOUT) {
        BaseCamera::lost_frames_count_bump_up();
        this->camera_status = ret;
        continue;
      }
      // ..or some other errors?
      if ((ret < 0) && !need_close_) {
        RCLCPP_ERROR(logger, "CAM[%s] - wait frame failed. %d", cam_id, ret);
        {
          std::lock_guard<std::mutex> lock(camera_mutex_);
          memset(image_.get(), 0x00, buffer_size_);
          set_timestamp();
        }
        BaseCamera::lost_frames_count_bump_up();
        this->camera_status = ret;
        continue;
      }

      // This is blocking if miliseconds_to_wait==-1
      ret = bvideo::isp_get_frame_buf(camera_handle_, &isp_buf_, miliseconds_to_wait);

      // Timeout, or some other errors?
      if ((ret != bvideo::RET_OK) && !need_close_) {
        bvideo::isp_put_frame_buf(camera_handle_, &isp_buf_);
        {
          std::lock_guard<std::mutex> lock(camera_mutex_);
          memset(image_.get(), 0x00, buffer_size_);
          set_timestamp();
        }
        BaseCamera::lost_frames_count_bump_up();
        this->camera_status = ret;
        if (ret == bvideo::RET_TRYAGAIN || ret == bvideo::RET_TIMEOUT) {
          RCLCPP_ERROR(logger, "CAM[%s] - timeout, will try again. %d", cam_id, ret);
        } else {
          RCLCPP_ERROR(logger, "CAM[%s] - get frame failed. %d", cam_id, ret);
        }
        bvideo::abnormal_info_t abnormal_info;
        if (!bvideo::isp_camera_get_abnormal_info(camera_handle_, &abnormal_info)) {
          RCLCPP_ERROR(logger,
                       "CAM[%s] abnormal info: ID: 0x%02X, type: 0x%02X, last_good_sequence: %u, "
                       "total_bad_frames: %u, total_frames: %u",
                       cam_id, abnormal_info.abnormal_id, abnormal_info.abnormal_type,
                       abnormal_info.last_good_sequence, abnormal_info.total_bad_frames,
                       abnormal_info.total_frames);
        } else {
          RCLCPP_ERROR(logger, "CAM[%s] failed to get abnormal information", cam_id);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(this->miliseconds_before_retry));
        continue;
      }

      // Got
      BaseCamera::lost_frames_count_reset();
      this->camera_status = 0;
      break;
    }
    auto& view(isp_buf_.views[this->view_idx_]);
    unsigned long timestamp =
          view.buf_utc_usec - (view.buf_monotonic_usec - (view.ts_usec - view.exposure_time));

    if (is_publish_raw()) {
      // RCLCPP_INFO(logger, "zhl CAM[%s] w=%d,h=%d 1", cam_id, width(), height());

      // sensor_msgs::msg::Image::UniquePtr raw_img(new sensor_msgs::msg::Image());
      // raw_img->header.frame_id = topic();
      // raw_img->header.stamp = rclcpp::Time(timestamp * 1000);
      // raw_img->height = height();
      // raw_img->width = width();
      // raw_img->encoding = encoding();
      // raw_img->is_bigendian = false;
      // raw_img->step = static_cast<sensor_msgs::msg::Image::_step_type>(width() * 3 / 2);
      // raw_img->data.resize(raw_img->step * height());

      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame 12,size=%d", cam_id, raw_img->data.size());

      // uint8_t *buf = &(raw_img->data[0]);
      // cv::Mat camera_image(height() * 3 / 2 , width(), CV_8UC1, buf);
      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame 12,size=%d", cam_id, camera_image.size());
      // memcpy((unsigned char *)buf, view.start, raw_img->data.size());

      // sensor_msgs::msg::Image::SharedPtr message =
      //   cv_bridge::CvImage(std_msgs::msg::Header(), encoding(), camera_image).toImageMsg();
      // message->header.stamp = rclcpp::Time(timestamp * 1000);
      // message->header.frame_id = topic();
      // message->width = raw_img->width ;
      // message->height = raw_img->height;
      // message->encoding = encoding();
      // raw_publisher_->publish(*message.get());

      cv::Mat camera_image(height() * 3 / 2, width(), CV_8UC1, view.start);
      // camera_image.resize(camera_image.total());
      // std::cout << "zhl CAM[" << cam_id << "] - request_frame 1, size=" << camera_image.total() << std::endl;
      // memcpy(camera_image.data, view.start, camera_image.total());
      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame 12,size=%ld", cam_id, camera_image.total());

      // std::string savePath = "/tmp/old.nv12";
      // auto frame_fd = fopen(savePath.c_str(), "wb");
      // auto s = fwrite(view.start, camera_image.total(), 1, frame_fd);
      // fclose(frame_fd);

      // std::string filename = "/tmp/output_image.png";
      // cv::imwrite(filename, camera_image);
      // std::cout << "zhl CAM[" << cam_id << "] - request_frame 2, :" << encoding() << std::endl;

      sensor_msgs::msg::Image::SharedPtr raw_msg=
          cv_bridge::CvImage(std_msgs::msg::Header(), encoding(), camera_image).toImageMsg();
      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame 20", cam_id);
      raw_msg->header.frame_id = topic();
      raw_msg->header.stamp = rclcpp::Time(timestamp * 1000);
      raw_msg->height = height();
      raw_msg->width = width();
      raw_msg->encoding = encoding();
      // std::cout << "zhl CAM[" << cam_id << "] - request_frame 2, /tmp/output_image.png:" << raw_msg->data.size() << std::endl;
      // raw_msg->is_bigendian = false;
      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame 30,size=%d,step=%d", cam_id,raw_msg->data.size(),raw_msg->step);
      // raw_msg->step = static_cast<sensor_msgs::msg::Image::_step_type>(width() * 3 / 2);
      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame 5", cam_id);
      raw_publisher_->publish(*raw_msg.get());
      // RCLCPP_INFO(logger, "zhl CAM[%s] - request_frame send", cam_id);
    }

    // Scale the frame
    input_buffer.buf_index = isp_buf_.buf_index;
    ret = bhwcv::bst_hwcv_do_scaler(hwcv_handle, scaler_mode, input_img, output_img, 1,
                                    &input_buffer, 1, &output_buffer);
    if (ret != bvideo::RET_OK) {
      // reset image_ and release isp buffer
      bvideo::isp_put_frame_buf(camera_handle_, &isp_buf_);
      {
        std::lock_guard<std::mutex> lock(camera_mutex_);
        memset(image_.get(), 0x00, buffer_size_);
        set_timestamp();
      }
      this->camera_status = ret;
      RCLCPP_ERROR(logger, "CAM[%s] - scalling frame failed: %d", cam_id, ret);
      continue;
    }

    // Update the frame buffer
    {
      std::lock_guard<std::mutex> lock(camera_mutex_);
      memcpy(image_.get(), (uint8_t*)output_buffer.uaddr, output_buffer.byte_used);
      // Set timestamp from ISP buffer
      this->set_timestamp(rclcpp::Time(timestamp * 1000));
    }
    this->camera_status = ret;
    bvideo::isp_put_frame_buf(camera_handle_, &isp_buf_);
  }

  // Should quit
  bhwcv::bst_hwcv_free_cv_buffer(hwcv_handle, &output_buffer);
  bhwcv::bst_hwcv_free_cv_buffer(hwcv_handle, &input_buffer);
  bhwcv::bst_hwcv_close(hwcv_handle);
  memset(image_.get(), 0x00, buffer_size_);
  RCLCPP_INFO(logger, "CAM[%s] - frame pulling stopped.", cam_id);
  this->pulling_stopped = true;
}

void IspCamera::close() {
  RCLCPP_INFO(this->get_logger(), "CAM[%s] closing...", camera_id().c_str());
  need_close_ = true;
  while (!this->pulling_stopped) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  };
  bvideo::isp_stop_capture(camera_handle_);
  bvideo::isp_close_video(camera_handle_);
  RCLCPP_INFO(this->get_logger(), "CAM[%s] closed", camera_id().c_str());
}

void IspCamera::getFrame(cv::Mat& outputFrame) {
  std::lock_guard<std::mutex> lock(camera_mutex_);
  auto ptr = image_.get();
  cv::Mat yuv12 = ptr == nullptr ? cv::Mat(output_height() * 3 / 2, output_width(), CV_8UC1,
                                           cv::Scalar(0, 0, 0))
                                 : cv::Mat(output_height() * 3 / 2, output_width(), CV_8UC1, ptr);
  yuv12.copyTo(outputFrame);
}

void IspCamera::copyToBuffer(uint8_t* fullBuffer, int index, int width, int height, int wstride,
                             int hstride) {
  // RCLCPP_INFO(this->get_logger(), "start to copy to buffer");
  try {
    uint8_t* y_dst;
    uint8_t* uv_dst;
    uint8_t* y_src;
    uint8_t* uv_src;
    int coor_x = 0;
    int coor_y = 0;

    if (index < 4) {
      coor_x = index % 2;
      coor_y = index / 2;
    } else {
      coor_x = index % 2;
      coor_y = 1;
    }

    y_dst = fullBuffer + coor_y * (height) * (wstride);
    y_dst += coor_x * width;
    y_src = image_.get();

    uv_src = image_.get() + (width * height);
    uv_dst = fullBuffer + wstride * hstride;        // skip all y area
    uv_dst += (coor_y * (height) * (wstride)) / 2;  // uv area is half
    uv_dst += coor_x * width;

    std::lock_guard<std::mutex> lock(camera_mutex_);
    for (int i = 0; i < height; i++) {
      // Copy Y component
      memcpy(y_dst, y_src, width);
      y_dst += wstride;
      y_src += width;
      // Copy UV component
      if (i % 2 == 0) {
        memcpy(uv_dst, uv_src, width);
        uv_dst += wstride;
        uv_src += width;
      }
    }
  } catch (const std::exception& e) {
    RCLCPP_INFO(this->get_logger(),
                "error happended when copy single image buffer to global buffer");
    std::cerr << e.what() << '\n';
  }
}

}  // namespace data
}  // namespace brainnet

#endif  // ENABLE_BSTISP
