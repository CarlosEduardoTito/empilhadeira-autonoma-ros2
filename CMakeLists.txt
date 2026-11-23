cmake_minimum_required(VERSION 3.8)
project(forklift_bot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch worlds config maps
  DESTINATION share/${PROJECT_NAME})

ament_package()
