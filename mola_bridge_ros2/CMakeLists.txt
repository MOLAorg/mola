# ------------------------------------------------------------------------------
#        A Modular Optimization framework for Localization and mApping
#                               (MOLA)
#
# Copyright (C) 2018-2026, Jose Luis Blanco-Claraco, contributors (AUTHORS.md)
# All rights reserved.
# Released under GNU GPL v3. See LICENSE file
# ------------------------------------------------------------------------------

# Minimum CMake vesion: limited by CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS
cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+

# Tell CMake we'll use C++ for use in its tests/flags
project(mola_bridge_ros2 LANGUAGES CXX)

# find dependencies:
find_package(mrpt_maps REQUIRED)

find_package(mrpt_libros_bridge QUIET)
if(NOT mrpt_libros_bridge_FOUND)
  message(STATUS "*NOTE*: Module mola_input_ros2 will NOT be built due to missing"
    "dependency mrpt_libros_bridge. Set mrpt_libros_bridge_DIR to enable it.")
  return()
endif()

# MOLA core dependencies:
# MOLA CMake scripts: "mola_xxx()"
find_package(mola_common REQUIRED)
find_mola_package(mola_kernel)

# Find ROS 2 pkgs:
mola_find_package_or_return(ament_cmake)
mola_find_package_or_return(diagnostic_msgs)
mola_find_package_or_return(geometry_msgs)
mola_find_package_or_return(nav_msgs)
mola_find_package_or_return(rcl_interfaces)
mola_find_package_or_return(rclcpp)
mola_find_package_or_return(sensor_msgs)
mola_find_package_or_return(geographic_msgs)
mola_find_package_or_return(tf2)
mola_find_package_or_return(tf2_ros)
mola_find_package_or_return(tf2_geometry_msgs)

find_package(gps_msgs QUIET) # optional

# MOLA ROS2 services:
mola_find_package_or_return(mola_msgs)
mola_find_package_or_return(mrpt_nav_interfaces)

# -----------------------
# define lib:
file(GLOB_RECURSE LIB_SRCS src/*.cpp src/*.h)
file(GLOB_RECURSE LIB_PUBLIC_HDRS include/*.h)

# Make sure workspace mrpt_libros_bridge include comes before Jazzy's includes
# to avoid picking up mrpt2 ros2bridge headers from the system install.
include_directories(BEFORE SYSTEM
  $<TARGET_PROPERTY:mrpt_libros_bridge::mrpt_libros_bridge,INTERFACE_INCLUDE_DIRECTORIES>
)

# This adds non-ROS deps. The rest are handled below with ament_target_dependencies()
# Packages used in the public header, loaded by the installed config:
set(PUBLIC_DEPS
  mola_kernel
  mrpt_maps
  rclcpp
  tf2
  tf2_ros
  rcl_interfaces
  diagnostic_msgs
  geometry_msgs
  geographic_msgs
  nav_msgs
  sensor_msgs
  tf2_geometry_msgs
  mrpt_nav_interfaces
  mola_msgs
)

mola_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES ${LIB_SRCS} ${LIB_PUBLIC_HDRS}
  PRIVATE_LINK_LIBRARIES
    mrpt_libros_bridge::mrpt_libros_bridge
    ${gps_msgs_TARGETS}
  PUBLIC_LINK_LIBRARIES
    mola::mola_kernel
    mrpt::mrpt_maps
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
    ${rcl_interfaces_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${geographic_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${tf2_geometry_msgs_TARGETS}
    ${mrpt_nav_interfaces_TARGETS}
    ${mola_msgs_TARGETS}
  CMAKE_DEPENDENCIES
    ${PUBLIC_DEPS}
    mrpt_libros_bridge
)

message(STATUS "Found: mrpt_libros_bridge_VERSION: ${mrpt_libros_bridge_VERSION}")

if (gps_msgs_FOUND)
  target_compile_definitions(${PROJECT_NAME} PRIVATE HAS_GPS_MSGS)
endif()


ament_export_dependencies()
# Export modern CMake targets
#ament_export_targets(export_${PROJECT_NAME})

if(BUILD_TESTING)
  #find_package(ament_cmake_gtest REQUIRED)
  #ament_add_gtest(${PROJECT_NAME}-test test/test_xxx.cpp)

  find_package(ament_lint_auto REQUIRED)

  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()


