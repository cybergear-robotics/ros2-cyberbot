cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(balance_host_tests C)
    enable_testing()
endif()

add_library(balance_host STATIC
    ../../src/balance.c
    ../../src/body_kinematics.c
    ../../src/body_position_reference.c
)
target_compile_features(balance_host PUBLIC c_std_11)
target_include_directories(balance_host PUBLIC ../../include)
target_compile_options(balance_host PRIVATE -Wall -Wextra -Werror)
target_link_libraries(balance_host PUBLIC m)

foreach(test balance_core body_position_reference kinematics model_kinematics balance_targets)
    add_executable(${test}_tests test_${test}.c)
    target_compile_options(${test}_tests PRIVATE -Wall -Wextra -Werror -UNDEBUG)
    target_link_libraries(${test}_tests PRIVATE balance_host)
    add_test(NAME ${test} COMMAND ${test}_tests)
endforeach()
