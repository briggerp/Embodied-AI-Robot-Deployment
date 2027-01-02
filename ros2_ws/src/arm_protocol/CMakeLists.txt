cmake_minimum_required(VERSION 3.22)
project(arm_protocol LANGUAGES CXX)

find_package(ament_cmake REQUIRED)

add_library(arm_protocol src/packets.cpp)
# The driver puts this code into a shared library, so it must work at any address.
set_target_properties(arm_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(arm_protocol PUBLIC cxx_std_17)
target_compile_options(arm_protocol PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Werror)
target_include_directories(arm_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS arm_protocol EXPORT export_arm_protocol
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_arm_protocol HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_packets test/test_packets.cpp)
  target_link_libraries(test_packets arm_protocol)
endif()

ament_package()
