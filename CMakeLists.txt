cmake_minimum_required(VERSION 3.16)
project(4wd_mecanum_controller LANGUAGES CXX)

option(ROBOT_ENABLE_LGPIO "Build the Raspberry Pi lgpio backend" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_library(robot_core
    cpp/src/controller.cpp
    cpp/src/mock_hardware.cpp
)
target_include_directories(robot_core PUBLIC cpp/include)
target_link_libraries(robot_core PUBLIC Threads::Threads)
target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(robot_controller
    cpp/src/main.cpp
    cpp/src/server.cpp
)
target_link_libraries(robot_controller PRIVATE robot_core)
target_compile_options(robot_controller PRIVATE -Wall -Wextra -Wpedantic)

if(ROBOT_ENABLE_LGPIO)
    find_path(LGPIO_INCLUDE_DIR lgpio.h REQUIRED)
    find_library(LGPIO_LIBRARY lgpio REQUIRED)
    target_sources(robot_core PRIVATE cpp/src/lgpio_hardware.cpp)
    target_include_directories(robot_core PRIVATE ${LGPIO_INCLUDE_DIR})
    target_link_libraries(robot_core PUBLIC ${LGPIO_LIBRARY})
    target_compile_definitions(robot_core PUBLIC ROBOT_ENABLE_LGPIO=1)
endif()

enable_testing()
add_executable(robot_cpp_tests cpp/tests/controller_tests.cpp)
target_link_libraries(robot_cpp_tests PRIVATE robot_core)
target_compile_options(robot_cpp_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME robot_cpp_tests COMMAND robot_cpp_tests)
