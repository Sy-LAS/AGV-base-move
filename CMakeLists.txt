cmake_minimum_required(VERSION 3.5)
project(agv_move CXX)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++1z -Wall -Wextra")
set(SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/slamware_sdk_linux-aarch64-gcc5.4/linux-aarch64-release")
include_directories(SYSTEM "${SDK_ROOT}/include")
link_directories("${SDK_ROOT}/lib")
add_executable(keyboard_control keyboard_control.cpp controller.cpp)
target_link_libraries(keyboard_control -Wl,--start-group rpos_robotplatforms_rpslamware rpos_framework
  boost_atomic boost_chrono boost_date_time boost_regex boost_system boost_thread boost_filesystem
  boost_random base64 jsoncpp rlelib crypto curl ssl cares z -Wl,--end-group pthread dl rt m)
add_executable(test_input test_input.cpp)
enable_testing()
add_test(NAME input COMMAND test_input)
