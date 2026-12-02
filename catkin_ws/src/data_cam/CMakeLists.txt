cmake_minimum_required(VERSION 3.20)
project(data_cam)

SET(CMAKE_BUILD_TYPE DEBUG)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake" ${CMAKE_MODULE_PATH})

# find ROS dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

# OpenCV
find_package(OpenCV REQUIRED)
message(STATUS "OpenCV found: ${OpenCV_INCLUDE_DIRS} ${OpenCV_LIBS}")

# FFMPEG
find_path(AVCODEC_INCLUDE_DIR libavcodec/avcodec.h)
find_library(AVCODEC_LIBRARY avcodec)
find_path(AVFORMAT_INCLUDE_DIR libavformat/avformat.h)
find_library(AVFORMAT_LIBRARY avformat)
find_path(AVUTIL_INCLUDE_DIR libavutil/avutil.h)
find_library(AVUTIL_LIBRARY avutil)
find_path(SWSCALE_INCLUDE_DIR libswscale/swscale.h)
find_library(SWSCALE_LIBRARY swscale REQUIRED)

# BSTISP
find_package(BSTISP REQUIRED)
add_compile_definitions(ENABLE_BSTISP)

# Executable
set(executable_name ${PROJECT_NAME}_node)
add_executable(
  ${executable_name} src/node_cam.cpp src/base_camera.cpp src/ip_camera.cpp
                     src/usb_camera.cpp src/isp_camera.cpp src/main.cpp)
target_include_directories(
  ${executable_name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
                            ${BSTISP_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

target_link_libraries(
  ${executable_name}
  ${BSTISP_LIBRARIES}
  ${OpenCV_LIBS}
  ${AVCODEC_LIBRARY}
  ${AVFORMAT_LIBRARY}
  ${AVUTIL_LIBRARY}
  ${SWSCALE_LIBRARY})
target_compile_features(${executable_name} PUBLIC cxx_std_17)
ament_target_dependencies(${executable_name} rclcpp sensor_msgs cv_bridge
                          diagnostic_msgs)

# Install
install(
  TARGETS ${executable_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
