cmake_minimum_required(VERSION 3.11)
project(twist_mux_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    controller_interface
    generate_parameter_library
    geometry_msgs
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()
# on_export_*_interfaces_list() reached Jazzy in controller_interface 4.44.0
find_package(controller_interface 4.44.0 REQUIRED)

generate_parameter_library(twist_mux_controller_parameters
                           src/twist_mux_controller_parameters.yaml)

add_library(twist_mux_controller SHARED src/twist_mux_controller.cpp)

target_include_directories(
  twist_mux_controller
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/twist_mux_controller>)
target_link_libraries(twist_mux_controller
                      PUBLIC twist_mux_controller_parameters)
target_link_libraries(
  twist_mux_controller
  PUBLIC controller_interface::controller_interface
         geometry_msgs::geometry_msgs
         hardware_interface::hardware_interface
         pluginlib::pluginlib
         rclcpp::rclcpp
         rclcpp_lifecycle::rclcpp_lifecycle
         realtime_tools::realtime_tools)
# Causes the visibility macros to use dllexport rather than dllimport, which is
# appropriate when building the dll but not consuming it.
target_compile_definitions(twist_mux_controller
                           PRIVATE "TWIST_MUX_CONTROLLER_BUILDING_DLL")
pluginlib_export_plugin_description_file(controller_interface
                                         velocity_input_plugin.xml)

install(DIRECTORY include/ DESTINATION include/twist_mux_controller)

install(
  TARGETS ${PROJECT_NAME} twist_mux_controller_parameters
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  set(TEST_ENV ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1)
  ament_add_gtest(test_twist_msg_subscriber test/test_twist_msg_subscriber.cpp
                  ENV ${TEST_ENV})
  target_link_libraries(test_twist_msg_subscriber twist_mux_controller)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
