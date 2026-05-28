cmake_minimum_required(VERSION 3.8)
project(jd_rc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Core library
add_library(jd_rc_core SHARED
  src/usb_transport.cpp
  src/device.cpp
  src/board.cpp
)
target_include_directories(jd_rc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(jd_rc_core PRIVATE -Wno-unused-parameter)

# Nodes
add_executable(jd_rc_node src/jd_rc_node.cpp)
ament_target_dependencies(jd_rc_node rclcpp sensor_msgs std_msgs std_srvs)
target_link_libraries(jd_rc_node jd_rc_core)

add_executable(board_node src/board_node.cpp)
ament_target_dependencies(board_node rclcpp sensor_msgs std_msgs std_srvs)
target_link_libraries(board_node jd_rc_core)

# CAN loopback test (standalone, no ROS2 dependency)
add_executable(can_loopback_test examples/can_loopback_test.cpp)
target_link_libraries(can_loopback_test jd_rc_core)
target_include_directories(can_loopback_test PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

install(TARGETS jd_rc_core jd_rc_node board_node can_loopback_test
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
