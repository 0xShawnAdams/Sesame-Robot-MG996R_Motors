cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(pico_serial_servo C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(pico_serial_servo
    main.cpp
)

target_link_libraries(pico_serial_servo
    pico_stdlib
    hardware_pwm
)

# Enable USB serial, disable UART serial (frees up GP0 and GP1 for servos)
pico_enable_stdio_usb(pico_serial_servo 1)
pico_enable_stdio_uart(pico_serial_servo 0)

pico_add_extra_outputs(pico_serial_servo)

