cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(ariadne_lora C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(ariadne_lora
    src/source/main.cpp
    src/source/position.cpp
)

target_include_directories(ariadne_lora PRIVATE
    src/include
)

target_link_libraries(ariadne_lora
    pico_stdlib
    hardware_i2c
    hardware_spi
)

pico_enable_stdio_usb(ariadne_lora 1)
pico_enable_stdio_uart(ariadne_lora 0)

pico_add_extra_outputs(ariadne_lora)