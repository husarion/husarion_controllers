# Copied and adapted from diff_drive_controller
# (https://github.com/ros-controls/ros2_controllers)

cmake_minimum_required(VERSION 3.11)
project(husarion_mecanum_drive_controller)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
    control_toolbox
    controller_interface
    generate_parameter_library
    geometry_msgs
    hardware_interface
    nav_msgs
    pluginlib
    rclcpp
    rclcpp_lifecycle
    rcpputils
    realtime_tools
    tf2
    tf2_msgs)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
# on_export_*_interfaces_list() reached Jazzy in controller_interface 4.44.0
find_package(controller_interface 4.44.0 REQUIRED)

# get include dirs from control_toolbox for the custom validators
get_target_property(TB_INCLUDE_DIRS control_toolbox::rate_limiter_parameters
                    INTERFACE_INCLUDE_DIRECTORIES)
generate_parameter_library(
  husarion_mecanum_drive_controller_parameters
  src/husarion_mecanum_drive_controller_parameter.yaml
  ${TB_INCLUDE_DIRS}/control_toolbox/custom_validators.hpp)

add_library(husarion_mecanum_drive_controller SHARED
            src/husarion_mecanum_drive_controller.cpp src/odometry.cpp)
target_include_directories(
  husarion_mecanum_drive_controller
  PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/husarion_mecanum_drive_controller>)
target_link_libraries(
  husarion_mecanum_drive_controller
  PUBLIC husarion_mecanum_drive_controller_parameters
         control_toolbox::rate_limiter_parameters)
target_link_libraries(
  husarion_mecanum_drive_controller
  PUBLIC control_toolbox::control_toolbox
         controller_interface::controller_interface
         geometry_msgs::geometry_msgs
         hardware_interface::hardware_interface
         nav_msgs::nav_msgs
         pluginlib::pluginlib
         rclcpp::rclcpp
         rclcpp_lifecycle::rclcpp_lifecycle
         rcpputils::rcpputils
         realtime_tools::realtime_tools
         tf2::tf2
         tf2_msgs::tf2_msgs)
pluginlib_export_plugin_description_file(controller_interface
                                         mecanum_drive_plugin.xml)

install(DIRECTORY include/
        DESTINATION include/husarion_mecanum_drive_controller)

install(
  TARGETS husarion_mecanum_drive_controller
          husarion_mecanum_drive_controller_parameters
  EXPORT export_husarion_mecanum_drive_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_limit_linear_speed test/test_limit_linear_speed.cpp)
  target_link_libraries(test_limit_linear_speed
                        husarion_mecanum_drive_controller)
endif()

ament_export_targets(export_husarion_mecanum_drive_controller
                     HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
