cmake_minimum_required(VERSION 3.16)
project(cyberbot_mujoco LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(cyberbot_balance REQUIRED)
find_package(mujoco REQUIRED)
find_package(glfw3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(EGL REQUIRED IMPORTED_TARGET egl)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_manager REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(model_kinematics tools/model_kinematics.c)
target_link_libraries(model_kinematics cyberbot_balance::balance)

add_library(cyberbot_mujoco_runtime SHARED src/runtime.cpp)
target_compile_features(cyberbot_mujoco_runtime PUBLIC cxx_std_17)
target_include_directories(cyberbot_mujoco_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(cyberbot_mujoco_runtime PUBLIC mujoco::mujoco)
ament_target_dependencies(cyberbot_mujoco_runtime PUBLIC hardware_interface rclcpp)

add_executable(simulator src/simulator.cpp)
target_link_libraries(simulator PUBLIC cyberbot_mujoco_runtime glfw PkgConfig::EGL)
ament_target_dependencies(simulator PUBLIC controller_manager diagnostic_msgs lifecycle_msgs nav_msgs rosgraph_msgs std_srvs)

ament_python_install_package(${PROJECT_NAME})
install(TARGETS simulator model_kinematics DESTINATION lib/${PROJECT_NAME})
install(TARGETS cyberbot_mujoco_runtime LIBRARY DESTINATION lib)
install(PROGRAMS tools/generate_model tools/keyboard_teleop tools/optimize_stationary
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(test_runtime test/test_runtime.cpp)
  target_link_libraries(test_runtime cyberbot_mujoco_runtime)
  ament_add_pytest_test(mujoco_model test/test_model.py TIMEOUT 180
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ENV CYBERBOT_MODEL_KINEMATICS=$<TARGET_FILE:model_kinematics>
      PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(mujoco_runtime test/test_ros_simulation.py TIMEOUT 120
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/test
    ENV CYBERBOT_MODEL_KINEMATICS=$<TARGET_FILE:model_kinematics>
      CYBERBOT_SIMULATOR=$<TARGET_FILE:simulator>
      CYBERBOT_RUNTIME_TEST=$<TARGET_FILE:test_runtime>
      PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(mujoco_launch test/test_launch.py TIMEOUT 90
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(mujoco_optimizer test/test_optimizer.py TIMEOUT 30
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
      PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
endif()

ament_package()
