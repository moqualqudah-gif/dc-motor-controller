cmake_minimum_required(VERSION 3.13)

# Pico 2 (RP2350) — must be set before pico_sdk_import
set(PICO_BOARD pico2 CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(motor_controller_fw C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(motor_fw
    src/main.c
    src/bridge.c
    src/encoder.c
    src/ina219.c
    src/control.c
    src/console.c
)

target_include_directories(motor_fw PRIVATE src)

target_link_libraries(motor_fw
    pico_stdlib
    hardware_pwm
    hardware_i2c
    hardware_watchdog
)

# Console on both transports: USB CDC (rungs 1–2, no 24V) and UART0/J4 (rung 3+)
pico_enable_stdio_usb(motor_fw 1)
pico_enable_stdio_uart(motor_fw 1)

pico_add_extra_outputs(motor_fw)   # .uf2 for BOOTSEL drag-and-drop
