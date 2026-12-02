#include <rclcpp/rclcpp.hpp>

#include "data_cam/node_cam.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions();
  auto node = std::make_shared<brainnet::data::NodeCamera>("data_cam", options);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}