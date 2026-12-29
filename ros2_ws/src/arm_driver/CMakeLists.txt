cmake_minimum_required(VERSION 3.22)
project(arm_driver LANGUAGES CXX)

find_package(ament_cmake REQUIRED)

# Task 1 in docs/driver_tasks.md. The library and its tests join the build as soon as
# src/link_monitor.cpp exists.
file(GLOB link_monitor_source CONFIGURE_DEPENDS src/link_monitor.cpp)
if(link_monitor_source)
  add_library(arm_driver ${link_monitor_source})
  target_compile_features(arm_driver PUBLIC cxx_std_17)
  target_compile_options(arm_driver PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Werror)
  target_include_directories(arm_driver PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
  install(TARGETS arm_driver EXPORT export_arm_driver
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
  ament_export_targets(export_arm_driver HAS_LIBRARY_TARGET)

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_link_monitor test/test_link_monitor.cpp)
    target_link_libraries(test_link_monitor arm_driver)
  endif()
else()
  message(STATUS "src/link_monitor.cpp is not written yet, so nothing is built")
endif()

ament_package()
