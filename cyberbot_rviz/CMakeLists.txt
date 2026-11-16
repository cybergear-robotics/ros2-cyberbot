cmake_minimum_required(VERSION 3.10)
project(cyberbot_rviz)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)
add_library(${PROJECT_NAME} SHARED
  src/robot_status_panel.cpp
  src/robot_commands_panel.cpp
  include/cyberbot_rviz_plugins/robot_status_panel.hpp
  include/cyberbot_rviz_plugins/robot_commands_panel.hpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} pluginlib rclcpp rviz_common sensor_msgs std_srvs)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY rviz/ DESTINATION share/${PROJECT_NAME}/rviz)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  add_executable(test_robot_status_panel test/test_robot_status_panel.cpp)
  target_link_libraries(test_robot_status_panel ${PROJECT_NAME})
  ament_add_test(robot_status_panel
    COMMAND ${CMAKE_COMMAND} -E env
      QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=213 ROS_LOCALHOST_ONLY=1
      $<TARGET_FILE:test_robot_status_panel>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  add_executable(test_robot_commands_panel test/test_robot_commands_panel.cpp)
  target_link_libraries(test_robot_commands_panel ${PROJECT_NAME})
  ament_add_test(robot_commands_panel
    COMMAND ${CMAKE_COMMAND} -E env
      QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=214 ROS_LOCALHOST_ONLY=1
      $<TARGET_FILE:test_robot_commands_panel>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
