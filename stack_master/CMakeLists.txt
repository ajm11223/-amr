cmake_minimum_required(VERSION 3.8)
project(stack_master)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config docs scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

ament_package()
