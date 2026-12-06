cmake_minimum_required(VERSION 3.10)
project(cyberbot_description)

find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)

install(
  DIRECTORY launch urdf mjcf assets
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/body_pose.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME body_pose
)

install(PROGRAMS scripts/odom_tf.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_tf
)

ament_package()
