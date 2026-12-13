if(ESP_PLATFORM)
    idf_component_register(
        SRCS "src/balance.c" "src/body_kinematics.c" "src/body_position_reference.c"
        INCLUDE_DIRS "include"
    )
    target_compile_features(${COMPONENT_LIB} PUBLIC c_std_11)
    return()
endif()

cmake_minimum_required(VERSION 3.16)
project(cyberbot_balance VERSION 0.1.0 LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_library(balance STATIC
    src/balance.c
    src/body_kinematics.c
    src/body_position_reference.c
)
add_library(cyberbot_balance::balance ALIAS balance)
set_target_properties(balance PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(balance PUBLIC c_std_11)
target_include_directories(balance PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(balance PUBLIC m)
install(TARGETS balance EXPORT export_balance ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_balance HAS_LIBRARY_TARGET)

find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(balance_controller SHARED ros/src/cyberbot_controller.cpp)
target_compile_features(balance_controller PUBLIC cxx_std_17)
target_link_libraries(balance_controller PUBLIC balance)
target_include_directories(balance_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/ros/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(balance_controller PUBLIC
    rclcpp rcl_interfaces controller_interface hardware_interface pluginlib
    lifecycle_msgs sensor_msgs geometry_msgs diagnostic_msgs realtime_tools
)
pluginlib_export_plugin_description_file(controller_interface ros/balance_controller_plugin.xml)
install(TARGETS balance_controller EXPORT export_balance_controller
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY ros/include/ DESTINATION include)
ament_export_targets(export_balance_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rcl_interfaces controller_interface hardware_interface
    pluginlib lifecycle_msgs sensor_msgs geometry_msgs diagnostic_msgs realtime_tools)

ament_python_install_package(tuning)
install(PROGRAMS
    tuning/cli/configure
    tuning/cli/lqr_tuner
    tuning/cli/lqr_tui
    DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY docs/ DESTINATION share/${PROJECT_NAME}/docs)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_controller ros/test/test_controller.cpp)
    target_link_libraries(test_controller balance_controller)
    find_package(ament_cmake_test REQUIRED)
    foreach(name balance_core body_position_reference kinematics model_kinematics balance_targets)
        add_executable(${name}_tests test/host/test_${name}.c)
        target_compile_options(${name}_tests PRIVATE -Wall -Wextra -Werror -UNDEBUG)
        target_link_libraries(${name}_tests PRIVATE balance)
        ament_add_test(${name}
            COMMAND $<TARGET_FILE:${name}_tests>
            GENERATE_RESULT_FOR_RETURN_CODE_ZERO
        )
    endforeach()
    find_package(ament_cmake_pytest REQUIRED)
    foreach(name lqr tuning)
        ament_add_pytest_test(test_${name} test/test_${name}.py
            APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
                PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
        )
    endforeach()
endif()

ament_package()
