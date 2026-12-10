cmake_minimum_required(VERSION 3.8)
project(bio_lab_logistics)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(bio_lab_interfaces REQUIRED)

add_executable(armando_cartesian_effort
  src/armando_cartesian_effort.cpp
)

target_include_directories(armando_cartesian_effort PUBLIC
  ${orocos_kdl_INCLUDE_DIRS}
)

ament_target_dependencies(armando_cartesian_effort
  rclcpp
  rclcpp_action
  std_msgs
  sensor_msgs
  geometry_msgs
  kdl_parser
  bio_lab_interfaces
)

target_link_libraries(armando_cartesian_effort
  ${orocos_kdl_LIBRARIES}
  Eigen3::Eigen
)

install(TARGETS
  armando_cartesian_effort
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
  scripts/initial_detach.py
  scripts/overhead_vision_node.py
  scripts/fra2mo_vision_node.py
  scripts/visual_nav_server.py
  scripts/gripper_service_node.py
  scripts/lab_coordinator.py
  scripts/plot_metrics.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY worlds launch urdf config rviz meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
