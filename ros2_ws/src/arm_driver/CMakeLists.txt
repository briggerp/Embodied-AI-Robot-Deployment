cmake_minimum_required(VERSION 3.22)
project(arm_driver LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(arm_protocol REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

set(warnings -Wall -Wextra -Wpedantic -Wconversion -Werror)

# Task 3 in docs/driver_tasks.md. This file and its tests join the build as soon as it exists.
file(GLOB arm_hardware_source CONFIGURE_DEPENDS src/arm_hardware.cpp)

add_library(arm_driver src/link_monitor.cpp src/udp_connection.cpp)
# The plugin below is a shared library, so the code it contains must work at any address.
set_target_properties(arm_driver PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(arm_driver PUBLIC cxx_std_17)
target_compile_options(arm_driver PRIVATE ${warnings})
target_include_directories(arm_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(arm_driver PUBLIC arm_protocol::arm_protocol)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS arm_driver EXPORT export_arm_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_arm_driver HAS_LIBRARY_TARGET)
ament_export_dependencies(arm_protocol)

add_executable(release_brakes src/release_brakes.cpp)
target_compile_options(release_brakes PRIVATE ${warnings})
target_link_libraries(release_brakes PRIVATE arm_driver)
install(TARGETS release_brakes DESTINATION lib/${PROJECT_NAME})

if(arm_hardware_source)
  add_library(arm_hardware SHARED ${arm_hardware_source})
  target_compile_options(arm_hardware PRIVATE ${warnings})
  target_link_libraries(arm_hardware PUBLIC
    arm_driver
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle)
  pluginlib_export_plugin_description_file(hardware_interface arm_hardware.xml)
  install(TARGETS arm_hardware DESTINATION lib)
endif()

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_link_monitor test/test_link_monitor.cpp)
  target_link_libraries(test_link_monitor arm_driver)

  ament_add_gtest(test_udp_connection test/test_udp_connection.cpp)
  target_link_libraries(test_udp_connection arm_driver)

  if(arm_hardware_source)
    ament_add_gtest(test_arm_hardware test/test_arm_hardware.cpp)
    target_link_libraries(test_arm_hardware arm_hardware)
  endif()
endif()

ament_package()
