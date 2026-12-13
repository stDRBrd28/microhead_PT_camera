cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD waveshare_rp2040_zero CACHE STRING "Board type")
include(pico_sdk_import.cmake)

project(microptz_fw C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(microptz_fw src/main.c src/ptz_core.c)
pico_generate_pio_header(microptz_fw ${CMAKE_CURRENT_LIST_DIR}/src/ws2812.pio)
target_compile_options(microptz_fw PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_link_libraries(microptz_fw
    pico_stdlib hardware_i2c hardware_pwm hardware_adc hardware_flash hardware_pio hardware_watchdog)

pico_enable_stdio_usb(microptz_fw 1)    # debug console / commands over the side USB-C
pico_enable_stdio_uart(microptz_fw 0)   # UART0 belongs to the protocol
pico_add_extra_outputs(microptz_fw)     # -> microptz_fw.uf2
