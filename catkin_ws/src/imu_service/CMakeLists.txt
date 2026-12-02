cmake_minimum_required(VERSION 3.8)
project(himu_service)

ADD_COMPILE_OPTIONS(-std=c++17)
ADD_COMPILE_OPTIONS(-std=c++17)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -pthread -std=c++0x -fexceptions")

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
  # set(CMAKE_BUILD_TYPE Debug)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_FLAGS_DEBUG
    "$ENV{CXXFLAGS} -O0 -Wall -g -ggdb -Wno-unused-parameter")
set(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O3 -Wall")

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Boost REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

# 根据架构决定是否查找 rosserial 和添加特定头文件路径
if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "x86|x86_64|amd64")
    message("Building for x86_64")
    # x86 专用设置（无 rosserial 和 qxwz）
    find_package(xbrain_msgs REQUIRED)
else()
    message("Building for ARM")
    # ARM 专用设置
    find_package(rosserial REQUIRED)  # 只在 ARM 下查找
    list(APPEND ARM_INCLUDE_DIRS /usr/include/qxwz)  # 只在 ARM 下添加
endif()

include_directories(
  ${Boost_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include/
  ./include/${PROJECT_NAME}
  include/ws_service
  include/ws_service/Bus
  include/ws_service/dbc_parse
  include/ws_service/Frame
  include/ws_service/udp
  ${ARM_INCLUDE_DIRS}  # 仅在 ARM 下非空
)

set(Dbc_parse_lib_DIR ${CMAKE_SOURCE_DIR}/lib/dbc)

if(${CMAKE_SYSTEM_PROCESSOR} MATCHES x86|x86_64|amd64)
  message("build in x86_64")
  set(Dbc_parse_lib_file_DIR ${Dbc_parse_lib_DIR}/x86/libdbcparse.a)
else()
  message("build in arm")
  set(Dbc_parse_lib_file_DIR ${Dbc_parse_lib_DIR}/arm/libdbcparse.a)
endif()

set(library_name ${PROJECT_NAME}_lib) #not sure where the lib locates originally in smoothodometry
set(dependencies
    rclcpp
    sensor_msgs
    nav_msgs
    geometry_msgs
    tf2_geometry_msgs
    tf2_ros
    tf2_eigen)


set(library_name odometry_lib)
file(GLOB sources ${CMAKE_CURRENT_SOURCE_DIR}/src/ESKF/*.cpp ${CMAKE_CURRENT_SOURCE_DIR}/src/map/*.cpp)

add_library(${library_name} SHARED ${sources})
ament_target_dependencies(${library_name} ${dependencies})
target_link_libraries(${library_name} Eigen3::Eigen ${Boost_LIBRARIES})


# 根据架构选择编译目标
if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "x86|x86_64|amd64")
    # x86 专用目标
    add_executable(${PROJECT_NAME}_test src/test_node.cpp)
    target_link_libraries(${PROJECT_NAME}_test 
        ${library_name}
    )
    ament_target_dependencies(${PROJECT_NAME}_test ${dependencies} xbrain_msgs)
    list(APPEND install_targets ${PROJECT_NAME}_test)
else()
    # ARM 专用目标
    add_executable(${PROJECT_NAME} 
        src/can_data_reader.cpp 
        src/himu_service_node.cpp 
        src/himu_service.cpp
        src/UDPInterface.cpp
    )
    target_link_libraries(${PROJECT_NAME} 
        ${Dbc_parse_lib_file_DIR} 
        ${library_name}
        ${rclcpp_LIBRARIES} 
        ssl 
        qxinertial  # 假设 qxinertial 是 ARM 专用库
        crypto  # 注意：x86 下去掉了 qxinertial
    )
    ament_target_dependencies(${PROJECT_NAME} rclcpp_components std_msgs)
    list(APPEND install_targets ${PROJECT_NAME})

endif()
list(APPEND install_targets ${library_name})
install(
    TARGETS ${install_targets}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include/)
install(
  DIRECTORY imuconfig launch rviz_cfg dbc
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


ament_export_include_directories(include)
ament_export_libraries(${library_name})
ament_export_dependencies(${dependencies})
ament_package()
