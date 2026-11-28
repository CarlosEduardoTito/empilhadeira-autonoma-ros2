cmake_minimum_required(VERSION 3.8)
project(forklift_bot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch worlds config maps models meshes ml
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/aruco_detector.py scripts/pallet_models.py
  scripts/pallet_detector.py scripts/pallet_pose.py scripts/safety_monitor.py
  scripts/localization_watchdog.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
