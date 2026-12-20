cmake_minimum_required(VERSION 3.8)
project(mobile_manipulator)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  meshes
  worlds
  maps
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/detect_object.py
  scripts/pick_and_place.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
