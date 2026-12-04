cmake_minimum_required(VERSION 3.8)
project(forklift_bot)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)

# plugin de mundo: corpo com colisao para as pessoas animadas (ver scripts/gen_people.py)
add_library(people_bodies SHARED src/people_bodies.cpp)
target_include_directories(people_bodies PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(people_bodies PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(people_bodies ${GAZEBO_LIBRARIES})
target_compile_options(people_bodies PRIVATE ${GAZEBO_CXX_FLAGS})
install(TARGETS people_bodies LIBRARY DESTINATION lib)

install(DIRECTORY urdf launch worlds config maps models meshes ml
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/aruco_detector.py scripts/pallet_models.py
  scripts/pallet_detector.py scripts/pallet_pose.py scripts/safety_monitor.py
  scripts/localization_watchdog.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
