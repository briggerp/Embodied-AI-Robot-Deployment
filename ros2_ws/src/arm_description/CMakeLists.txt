cmake_minimum_required(VERSION 3.22)
project(arm_description NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})

ament_package()
