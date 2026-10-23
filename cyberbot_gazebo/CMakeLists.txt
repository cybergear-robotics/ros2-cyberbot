cmake_minimum_required(VERSION 3.5)
project(cyberbot_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch worlds config
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
