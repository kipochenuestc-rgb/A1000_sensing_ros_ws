#include "data_cam/node_cam.hpp"

namespace brainnet {
namespace data {

using namespace std::chrono_literals;

const unsigned int FPS_SUMMARY_STEP = 100;
const unsigned int ERR_REPORT_MSG_COUNT = 100;
const double ERR_REPORT_INTERVAL = 3.0;

NodeCamera::NodeCamera(std::string name, rclcpp::NodeOptions options) : Node(name, options) {
  // Logger setup
  auto logger = this->get_logger();
  RCLCPP_INFO(logger, "Node initializing...");

  // // Create diagnostics publisher
  // diagnostic_publisher =
  //     this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/data_cam/Diagnostic", 10);
  auto diag_msg = diagnostic_msgs::msg::DiagnosticArray();
  diag_msg.header.stamp = rclcpp::Clock().now();
  diag_msg.header.frame_id = "camera";
  diagnostic_msgs::msg::DiagnosticStatus status;

  // 消息发布频率
  this->declare_parameter("pub_fps", 0);
  int pub_fps = this->get_parameter("pub_fps").as_int();
  RCLCPP_INFO(logger, "Publish frequency: %d Hz", pub_fps);

  // 全局图像模式配置
  this->declare_parameter("global", true);
  global = this->get_parameter("global").as_bool();
  std::string global_topic = this->declare_parameter("global_topic", "/Data_Cam_Global");
  this->get_parameter("global_topic").as_string();

  // 摄像头数量
  this->declare_parameter("camera_count", 0);
  camera_count = this->get_parameter("camera_count").as_int();
  RCLCPP_INFO(logger, "Total cameras : %d", camera_count);
  for (int index = 0; index < camera_count; index++) {
    // 摄像头名称
    std::string node = "camera_" + std::to_string(index);
    RCLCPP_INFO(logger, "- %s", node.c_str());

    // 启用状态
    this->declare_parameter(node + ".enabled", false);
    bool enabled = this->get_parameter(node + ".enabled").as_bool();
    RCLCPP_INFO(logger, "  Enabled: %s", enabled ? "true" : "false");
    if (!enabled) {
      continue;
    }

    // 摄像头参数
    this->declare_parameter(node + ".topic", "Data_Cam_front");
    this->declare_parameter(node + ".crop_x0", 0);
    this->declare_parameter(node + ".crop_y0", 0);
    this->declare_parameter(node + ".crop_w", 0);
    this->declare_parameter(node + ".crop_h", 0);
    this->declare_parameter(node + ".camera_id", "");
    this->declare_parameter(node + ".type", 0);
    this->declare_parameter(node + ".view_id", 0);
    this->declare_parameter(node + ".fps", 10);
    this->declare_parameter(node + ".scaler", 1.0);

    std::string topic = this->get_parameter(node + ".topic").as_string();
    int crop_x0 = this->get_parameter(node + ".crop_x0").as_int();
    int crop_y0 = this->get_parameter(node + ".crop_y0").as_int();
    int crop_w = this->get_parameter(node + ".crop_w").as_int();
    int crop_h = this->get_parameter(node + ".crop_h").as_int();
    std::string camera_id = this->get_parameter(node + ".camera_id").as_string();
    int camera_type = this->get_parameter(node + ".type").as_int();
    int view_id = this->get_parameter(node + ".view_id").as_int();
    int fps = this->get_parameter(node + ".fps").as_int();
    float scaler = this->get_parameter(node + ".scaler").as_double();

    RCLCPP_INFO(logger, "  topic: %s", topic.c_str());
    RCLCPP_INFO(logger, "  id: %s", camera_id.c_str());
    RCLCPP_INFO(logger, "  type: %d", camera_type);
    RCLCPP_INFO(logger, "  view_id: %d", view_id);
    RCLCPP_INFO(logger, "  FPS: %d", fps);
    RCLCPP_INFO(logger, "  scale: %f", scaler);
    RCLCPP_INFO(logger, "  crop: x0 %d, y0 %d, w %d, h %d", crop_x0, crop_y0, crop_w, crop_h);

    std::shared_ptr<BaseCamera> camera = nullptr;
    switch (camera_type) {
      case 1: {
        camera = std::make_shared<IpCamera>(camera_id, topic, this);
        break;
      }
#ifdef ENABLE_BSTISP
      case 2: {
        camera = std::make_shared<IspCamera>(camera_id, topic, this, view_id, true);
        break;
      }
#endif
      case 0:
      default: {
        camera = std::make_shared<UsbCamera>(camera_id, topic, this);
        break;
      }
    }
    camera->setCrop(crop_x0, crop_y0, crop_w, crop_h);
    camera->setFps(fps);
    camera->setScaler(scaler);

    cameras.push_back(std::move(camera));

    // publishers
    if (!global) {
      auto publisher =
          this->create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS());
      publishers.push_back(publisher);
    }
  }

  // Init the cameras
  if (cameras.size() == 0) {
    RCLCPP_ERROR(logger, "No camera enabled!");
    // status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    // status.name = "camera";
    // status.hardware_id = "camera";
    // status.message = "No camera enabled! Is the config file correct?";
    // diag_msg.status.push_back(status);
    // this->->publish(diag_msg);
    // throw std::runtime_error("No camera enabled!");
  }
  for (auto camera : cameras) {
    int ret = camera->open();
    if (ret != 0) {
      RCLCPP_ERROR(logger, "Error opening camera %s", camera->camera_id().c_str());
      // status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      // status.name = "camera";
      // status.hardware_id = "camera";
      // status.message = "Error opening camera";
      // diag_msg.status.push_back(status);
      // this->diagnostic_publisher->publish(diag_msg);
      throw std::runtime_error("Error opening camera");
    }
    ret = camera->start();
    if (ret != 0) {
      RCLCPP_ERROR(logger, "Error streaming camera %s", camera->camera_id().c_str());
      // status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      // status.name = "camera";
      // status.hardware_id = "camera";
      // status.message = "Error capturing frames";
      // diag_msg.status.push_back(status);
      // this->diagnostic_publisher->publish(diag_msg);
      throw std::runtime_error("Error capturing frames");
    }
  }
  RCLCPP_INFO(logger, "All cameras initialized");

  if (global) {
    global_width = cameras.front().get()->output_width() * 2;
    int last_height = cameras.size() == 5 ? cameras.back().get()->output_height() : 0;
    global_height = cameras.front().get()->output_height() * 2 + last_height;
    full_image_buffer = (uint8_t*)malloc(global_width * global_height * 3 / 2 * sizeof(uint8_t));
    RCLCPP_INFO(logger, "Global image mode: %s, width: %d, height: %d", global ? "true" : "false",
                global_width, global_height);
  }

  // Subscriber
  timestamp_subscriber = this->create_subscription<builtin_interfaces::msg::Time>(
      "/pointscloud_time", 1,
      [this](builtin_interfaces::msg::Time::UniquePtr msg) { this->sync_timestamp = *msg; });

  // Publisher
  if (global) {
    auto publisher =
        this->create_publisher<sensor_msgs::msg::Image>(global_topic, rclcpp::SensorDataQoS());
    publishers.push_back(publisher);
  }

  // Timed callback
  milliseconds pub_period{1000 / pub_fps};
  camera_timer =
      this->create_wall_timer(pub_period, std::bind(&NodeCamera::camera_publish_callback, this));

  // Signin
  // status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  // status.name = "camera";
  // status.hardware_id = "camera";
  // status.message = "ready";
  // diag_msg.status.push_back(status);
  // this->diagnostic_publisher->publish(diag_msg);
  RCLCPP_INFO(logger, "Node Ready");
}

NodeCamera::~NodeCamera() {
  for (auto camera : cameras) {
    camera->close();
  }
  cameras.clear();
  publishers.clear();
  free(full_image_buffer);
  RCLCPP_INFO(this->get_logger(), "Total published msgs: %lu", msg_count);
  RCLCPP_INFO(this->get_logger(), "Node shutdown");
}

void NodeCamera::camera_publish_callback() {
  // Logger setup
  auto logger = this->get_logger();
  bool cam_ok = true;

  if (global) {
    // Warn upstream if any thing goes wrong.
    for (unsigned index = 0; index < cameras.size(); index++) {
      auto& cam = cameras[index];
      int cam_status = cam->get_camera_status();
      if ((cam_status != 0) && (cam->lost_frames_count() > ERR_REPORT_MSG_COUNT) &&
          (rclcpp::Clock().now().seconds() - this->last_error_msg_timestamp >
           ERR_REPORT_INTERVAL)) {
        RCLCPP_WARN(logger, "Camera %s status invalid: %d", cam->camera_id().c_str(), cam_status);
        cam_ok = cam_ok && (cam_status == 0);
        auto diag_msg = diagnostic_msgs::msg::DiagnosticArray();
        diag_msg.header.stamp = rclcpp::Clock().now();
        diag_msg.header.frame_id = "camera";
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.name = "camera";
        status.hardware_id = "camera";
        status.message = "Camera status invalid";
        diagnostic_msgs::msg::KeyValue kv;
        // kv.key = std::string("camera_id");
        // kv.value = cam->camera_id();
        // status.values.push_back(kv);
        // kv.key = std::string("code");
        // kv.value = std::to_string(cam_status);
        // status.values.push_back(kv);
        // diag_msg.status.push_back(status);
        // this->diagnostic_publisher->publish(diag_msg);
        this->last_error_msg_timestamp = rclcpp::Clock().now().seconds();
      }
    }

    // Timestamp from camera
    rclcpp::Time timestamp_latest;
    for (unsigned index = 0; index < cameras.size(); index++) {
      rclcpp::Time timestamp_current = cameras[index]->get_timestamp();
      if (timestamp_current.seconds() == 0) {
        RCLCPP_ERROR(logger, "CAM[%s] get timestamp failed. Is this cam running?",
                     cameras[index]->camera_id().c_str());
        continue;
      }
      if (timestamp_latest < timestamp_current) {
        timestamp_latest = timestamp_current;
      }
    }

    // Matching
    // Advance on input attempts: skipped frames must not hold the sync gate forever.
    if (cam_ok && (sync_check_count++ % FPS_SUMMARY_STEP == 0)) {
      double lidar_ts = this->sync_timestamp.sec + this->sync_timestamp.nanosec * 1e-9;
      double offset = timestamp_latest.seconds() - lidar_ts;
      if (fabs(offset) > 0.2) {
        RCLCPP_WARN(logger, "Syncing error. cam: %.6f, lidar: %.6f, offset: %.6f",
                    timestamp_latest.seconds(), lidar_ts, offset);
      }
      if ((0.05 < offset) && (offset < 0.1)) {
        RCLCPP_INFO(logger, "Should Skip: %.6f", offset);
        this->should_skip = true;
      }
      if (offset <= 0.0) {
        RCLCPP_INFO(logger, "Should Skip: %.6f", offset);
        this->should_skip = true;
      }
    }

    // Skip current frame?
    if (this->should_skip) {
      RCLCPP_DEBUG(logger, "Skipped");
      this->should_skip = false;
      return;
    }

    // Collect frames from all cameras.
    std::vector<cv::Mat> all_views(cameras.size(), cv::Mat());
    for (unsigned index = 0; index < cameras.size(); index++) {
      cameras[index]->getFrame(all_views[index]);
    }

    // Stack all frames into one big image
    memset(full_image_buffer, 0x00, global_width * global_height * 3 / 2);
    int wstride = global_width;
    int hstride = global_height;
    // height of camera_04 is 2x of 0~3, so the height should be 1
    int grid_x_idx[5] = {0, 1, 0, 1, 0};
    int grid_y_idx[5] = {0, 0, 1, 1, 2};
    int y_offset = 0;
    for (unsigned index = 0; index < cameras.size(); index++) {
      uint8_t* y_dst;
      uint8_t* uv_dst;
      uint8_t* y_src;
      uint8_t* uv_src;
      if (grid_x_idx[index] == 0 && grid_y_idx[index] > 0) {
        y_offset += cameras[index - 1]->output_height();
      }
      y_dst = full_image_buffer + y_offset * (wstride);
      y_dst += grid_x_idx[index] * cameras[index]->output_width();
      y_src = (uint8_t*)all_views[index].data;
      uv_src = y_src + (cameras[index]->output_width() * cameras[index]->output_height());
      uv_dst = full_image_buffer + wstride * hstride;  // skip all y area
      uv_dst += (y_offset * (wstride)) / 2;            // uv area is half
      uv_dst += grid_x_idx[index] * cameras[index]->output_width();

      for (int i = 0; i < cameras[index]->output_height(); i++) {
        // Copy Y component
        memcpy(y_dst, y_src, cameras[index]->output_width());
        y_dst += wstride;
        y_src += cameras[index]->output_width();
        // Copy UV component
        if (i % 2 == 0) {
          memcpy(uv_dst, uv_src, cameras[index]->output_width());
          uv_dst += wstride;
          uv_src += cameras[index]->output_width();
        }
      }
    }

    // Image to be published
    cv::Mat camera_image(global_height * 3 / 2, global_width, CV_8UC1, full_image_buffer);
    const std::string encoding = cameras[0]->encoding();
    cv::Size image_size = camera_image.size();

    // Message to be published
    sensor_msgs::msg::Image::SharedPtr message =
        cv_bridge::CvImage(std_msgs::msg::Header(), encoding, camera_image).toImageMsg();
    message->header.stamp = timestamp_latest;
    message->header.frame_id = cameras[0]->topic();
    message->width = image_size.width;
    message->height = image_size.height;
    message->encoding = encoding;
    publishers[0]->publish(*message.get());

    // Show FPS and send heartbeat
    if (msg_count == 0) this->fps_timestamp = timestamp_latest.seconds();
    if (cam_ok && (++msg_count % FPS_SUMMARY_STEP == 0)) {
      double fps = FPS_SUMMARY_STEP / (timestamp_latest.seconds() - this->fps_timestamp);
      this->fps_timestamp = timestamp_latest.seconds();
      RCLCPP_INFO(logger, "published msgs: %lu, FPS: %f", msg_count, fps);
      auto diag_msg = diagnostic_msgs::msg::DiagnosticArray();
      diag_msg.header.stamp = rclcpp::Clock().now();
      diag_msg.header.frame_id = "camera";
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.name = "camera";
      status.message = "running";
      status.hardware_id = "camera";
      diagnostic_msgs::msg::KeyValue kv;
      // kv.key = std::string("fps");
      // kv.value = std::to_string(fps);
      // status.values.push_back(kv);
      // kv.key = std::string("frames_published");
      // kv.value = std::to_string(this->msg_count);
      // status.values.push_back(kv);
      // diag_msg.status.push_back(status);
      // this->diagnostic_publisher->publish(diag_msg);
    }
  } else {
    // publish 5 camera topics
    cv::Mat camera_image;
    for (unsigned index = 0; index < cameras.size(); index++) {
      cameras[index]->getFrame(camera_image);
      if (camera_image.empty()) {
        return;
      }
      const std::string encoding = cameras[index]->encoding();
      cv::Size image_size = camera_image.size();
      sensor_msgs::msg::Image::SharedPtr message =
          cv_bridge::CvImage(std_msgs::msg::Header(), encoding, camera_image).toImageMsg();
      message->header.stamp = rclcpp::Clock().now();
      message->header.frame_id = cameras[index]->topic();
      message->width = image_size.width;
      message->height = image_size.height;
      message->encoding = encoding;
      publishers[index]->publish(*message.get());
    }
  }

  // Switch the skipping flag
  this->should_skip = !this->should_skip;
}

}  // namespace data
}  // namespace brainnet