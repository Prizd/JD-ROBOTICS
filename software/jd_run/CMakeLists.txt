cmake_minimum_required(VERSION 3.10)
project(jd_run)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(JD_RC_DIR /home/lhy/JD-Robotics/software/jd_sdk/install/jd_rc)

add_executable(jd_run_node node.cpp)
target_include_directories(jd_run_node PRIVATE ${JD_RC_DIR}/include)
target_link_directories(jd_run_node PRIVATE ${JD_RC_DIR}/lib)
ament_target_dependencies(jd_run_node rclcpp sensor_msgs std_msgs std_srvs)
target_link_libraries(jd_run_node jd_rc_core)

install(TARGETS jd_run_node DESTINATION lib/${PROJECT_NAME})
ament_package()
