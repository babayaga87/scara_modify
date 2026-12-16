cmake_minimum_required(VERSION 3.16)
project(EziServoStarter LANGUAGES CXX)

find_package(Threads REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(ezi_servo_test
    src/main.cpp
    src/DriverConnection.cpp
    src/serial_controller.cpp
)

target_include_directories(ezi_servo_test PRIVATE include)
target_link_libraries(ezi_servo_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/lib/libEziMOTIONPlusR.so"
    Threads::Threads
)
set_target_properties(ezi_servo_test PROPERTIES
    BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/lib"
)