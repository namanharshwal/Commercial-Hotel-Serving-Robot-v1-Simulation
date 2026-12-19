# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)

cmake_minimum_required(VERSION 3.8)
project(nammy_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets Core Gui)

set(CMAKE_AUTOMOC ON)

# Compile RViz2 panel plugins for Docking Station and Camera
add_library(nammy_navigation_rviz_plugins SHARED
  include/nammy_navigation/docking_station_panel.hpp
  include/nammy_navigation/camera_panel.hpp
  include/nammy_navigation/clock_direction_widget.hpp
  src/docking_station_panel.cpp
  src/camera_panel.cpp
  src/clock_direction_widget.cpp
)

target_include_directories(nammy_navigation_rviz_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(nammy_navigation_rviz_plugins
  rclcpp
  rviz_common
  pluginlib
  sensor_msgs
  std_msgs
)

target_link_libraries(nammy_navigation_rviz_plugins
  Qt5::Widgets
  Qt5::Core
  Qt5::Gui
)

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(
  TARGETS nammy_navigation_rviz_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES plugins_description.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch config rviz behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/waypoint_collector.py
    scripts/waypoint_follower.py
    scripts/hotel_docking_server.py
    scripts/hotel_rviz_panel.py
    scripts/hotel_autonomous_service.py
    scripts/sim_ultrasonic_battery_node.py
    scripts/hotel_food_service_director.py
    scripts/v2_elevator_controller.py
    scripts/v2_multimap_manager.py
    scripts/v2_multifloor_service_director.py
    scripts/v2_multifloor_slam_mapper.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(nammy_navigation_rviz_plugins)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp rviz_common pluginlib sensor_msgs std_msgs)

ament_package()
