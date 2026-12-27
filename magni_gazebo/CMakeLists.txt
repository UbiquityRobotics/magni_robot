cmake_minimum_required(VERSION 3.8)
project(magni_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  media
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
