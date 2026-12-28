cmake_minimum_required(VERSION 3.16)
project(EziServoStarter LANGUAGES CXX)

find_package(Threads REQUIRED)

set(AXIS 2 CACHE STRING "Number of servo axes")
if(NOT AXIS MATCHES "^(1|2|3|5|6)$")
    message(FATAL_ERROR "AXIS must be one of 1, 2, 3, 5, or 6")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(ezi_servo_test
    src/main.cpp
    src/DriverConnection.cpp
    src/serial_controller.cpp
)

add_executable(serial_port_test
    src/serial_port_test.cpp
    src/serial_controller.cpp
)

target_include_directories(ezi_servo_test PRIVATE include)
target_include_directories(serial_port_test PRIVATE include)
target_compile_definitions(ezi_servo_test PRIVATE AXIS_${AXIS})
target_link_libraries(ezi_servo_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/lib/libEziMOTIONPlusR.so"
    Threads::Threads
)
target_link_libraries(serial_port_test PRIVATE Threads::Threads)
set_target_properties(ezi_servo_test PROPERTIES
    BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/lib"
)