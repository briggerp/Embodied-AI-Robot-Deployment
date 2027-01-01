cmake_minimum_required(VERSION 3.22)
project(arm_driver LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(arm_protocol REQUIRED)

set(warnings -Wall -Wextra -Wpedantic -Wconversion -Werror)

# The tasks are in docs/driver_tasks.md. A source file and its tests join the build as soon as
# the file exists.
file(GLOB udp_connection_source CONFIGURE_DEPENDS src/udp_connection.cpp)
file(GLOB release_brakes_source CONFIGURE_DEPENDS src/release_brakes.cpp)

add_library(arm_driver src/link_monitor.cpp ${udp_connection_source})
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

if(release_brakes_source)
  add_executable(release_brakes ${release_brakes_source})
  target_compile_options(release_brakes PRIVATE ${warnings})
  target_link_libraries(release_brakes PRIVATE arm_driver)
  install(TARGETS release_brakes DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_link_monitor test/test_link_monitor.cpp)
  target_link_libraries(test_link_monitor arm_driver)

  if(udp_connection_source)
    ament_add_gtest(test_udp_connection test/test_udp_connection.cpp)
    target_link_libraries(test_udp_connection arm_driver)
  endif()
endif()

ament_package()
