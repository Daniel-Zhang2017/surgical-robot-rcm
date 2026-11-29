cmake_minimum_required(VERSION 3.8)
project(panda_rcm_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(rcm_node src/rcm_node.cpp)
ament_target_dependencies(rcm_node
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  kdl_parser
  orocos_kdl
)

install(TARGETS
  rcm_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
