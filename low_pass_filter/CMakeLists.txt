cmake_minimum_required(VERSION 3.11)
project(low_pass_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    control_toolbox
    controller_interface
    generate_parameter_library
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

generate_parameter_library(low_pass_filter_parameters
                           src/low_pass_filter_parameters.yaml)

add_library(low_pass_filter SHARED src/low_pass_filter.cpp)

target_include_directories(
  low_pass_filter PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include/low_pass_filter>)
target_link_libraries(low_pass_filter PUBLIC low_pass_filter_parameters)
target_link_libraries(
  low_pass_filter
  PUBLIC control_toolbox::control_toolbox
         controller_interface::controller_interface
         hardware_interface::hardware_interface
         pluginlib::pluginlib
         rclcpp::rclcpp
         rclcpp_lifecycle::rclcpp_lifecycle
         realtime_tools::realtime_tools)
# Causes the visibility macros to use dllexport rather than dllimport, which is
# appropriate when building the dll but not consuming it.
target_compile_definitions(low_pass_filter
                           PRIVATE "low_pass_filter_BUILDING_DLL")
pluginlib_export_plugin_description_file(controller_interface
                                         low_pass_filter_plugin.xml)

install(DIRECTORY include/ DESTINATION include/low_pass_filter)

install(
  TARGETS ${PROJECT_NAME} low_pass_filter_parameters
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
