cmake_minimum_required(VERSION 3.16)  
project(lidar_service_4lidars)  

if(NOT CAMKE_BUILD_TYPE OR CMAKE_BUILD_TYPE STREQUAL "")
  set(CMAKE_BUILD_TYPE "Release")
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3") 
endif()

# 找到ament_cmake，这是ROS 2的CMake宏和函数的集合  
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(builtin_interfaces REQUIRED)



# 添加可执行文件  
add_executable(${PROJECT_NAME} main.cpp src/lidar_service.cpp src/lidar_service.hpp)
ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs visualization_msgs geometry_msgs sensor_msgs diagnostic_msgs PCL)  

# 链接rclcpp  
target_link_libraries(${PROJECT_NAME} ${rclcpp_LIBRARIES})  

# 添加自定义算法库路径和链接
target_link_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/lib)
target_link_libraries(${PROJECT_NAME} lidar_service_algo)

if(CMAKE_INSTALL_RPATH)
    set(_final_rpath "${CMAKE_INSTALL_RPATH};$ORIGIN")
else()
    set(_final_rpath "$ORIGIN")
endif()

set_target_properties(${PROJECT_NAME} PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "${_final_rpath}"
    INSTALL_RPATH_USE_LINK_PATH TRUE
)

# set_target_properties(${PROJECT_NAME} PROPERTIES
#     BUILD_WITH_INSTALL_RPATH TRUE
#     INSTALL_RPATH "$ORIGIN"
#     INSTALL_RPATH_USE_LINK_PATH TRUE
# )

# 设置安装目标  
install(TARGETS  
${PROJECT_NAME}  
  DESTINATION lib/${PROJECT_NAME}
)

# 安装共享库文件
install(FILES 
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/liblidar_service_algo.so
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/liblidar_service_algo.so.1
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/liblidar_service_algo.so.1.0
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/liblidar_service_algo.so.1.0.1
    DESTINATION lib/${PROJECT_NAME}
)

# 安装头文件
install(FILES 
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/lidar_service_algo.hpp
    DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY calibration/
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()