cmake_minimum_required(VERSION 3.22)
project(arm_sim LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(arm_protocol REQUIRED)
find_package(Threads REQUIRED)
find_package(glfw3 QUIET)
find_package(OpenGL QUIET)

include(FetchContent)
FetchContent_Declare(mujoco
  URL https://github.com/google-deepmind/mujoco/releases/download/4.2.0/mujoco-4.2.0-linux-x86_64.tar.gz
  URL_HASH SHA256=dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(mujoco)

add_library(mujoco SHARED IMPORTED)
set_target_properties(mujoco PROPERTIES
  IMPORTED_LOCATION ${mujoco_SOURCE_DIR}/lib/libmujoco.so.4.2.0
  IMPORTED_SONAME libmujoco.so.4.2.0
  INTERFACE_INCLUDE_DIRECTORIES ${mujoco_SOURCE_DIR}/include)

set(warnings -Wall -Wextra -Wpedantic -Wconversion -Wno-sign-conversion -Werror)

add_library(arm_sim_core STATIC src/arm.cpp src/link.cpp src/unit.cpp)
target_compile_features(arm_sim_core PUBLIC cxx_std_17)
target_compile_options(arm_sim_core PRIVATE ${warnings})
target_include_directories(arm_sim_core PUBLIC include)
target_link_libraries(arm_sim_core PUBLIC arm_protocol::arm_protocol mujoco)

add_executable(arm_sim src/main.cpp)
target_compile_options(arm_sim PRIVATE ${warnings})
target_link_libraries(arm_sim PRIVATE arm_sim_core Threads::Threads ament_index_cpp::ament_index_cpp)
set_target_properties(arm_sim PROPERTIES INSTALL_RPATH "$ORIGIN/..")

if(glfw3_FOUND AND OpenGL_FOUND)
  target_sources(arm_sim PRIVATE src/viewer.cpp)
  target_compile_definitions(arm_sim PRIVATE ARM_SIM_VIEWER)
  target_link_libraries(arm_sim PRIVATE glfw OpenGL::GL)
else()
  message(STATUS "GLFW not found, so arm_sim is built without --view")
endif()

install(TARGETS arm_sim DESTINATION lib/${PROJECT_NAME})
install(FILES ${mujoco_SOURCE_DIR}/lib/libmujoco.so.4.2.0 DESTINATION lib)
install(DIRECTORY model DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(arm_description REQUIRED)

  ament_add_gtest(test_arm test/test_arm.cpp)
  target_link_libraries(test_arm arm_sim_core)
  target_compile_definitions(test_arm PRIVATE
    SCENE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/scene.xml"
    ARM_PATH="${CMAKE_CURRENT_SOURCE_DIR}/model/arm.xml"
    URDF_PATH="${arm_description_DIR}/../urdf/arm.urdf")

  ament_add_pytest_test(test_network test/test_network.py
    ENV ARM_SIM=$<TARGET_FILE:arm_sim>
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
  # The program looks up its model through the package index, which is filled on install.
  file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/test_prefix/share/ament_index/resource_index/packages)
  file(TOUCH ${CMAKE_CURRENT_BINARY_DIR}/test_prefix/share/ament_index/resource_index/packages/arm_sim)
  file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/test_prefix/share/arm_sim)
  file(CREATE_LINK ${CMAKE_CURRENT_SOURCE_DIR}/model
    ${CMAKE_CURRENT_BINARY_DIR}/test_prefix/share/arm_sim/model SYMBOLIC)
endif()

ament_package()
