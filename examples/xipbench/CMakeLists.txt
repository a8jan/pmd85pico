set(PROJECT_NAME pmd85pico_xipbench)

cmake_minimum_required(VERSION 3.13...3.27)
include(pico_sdk_import.cmake)
project(${PROJECT_NAME} C CXX ASM)
pico_sdk_init()

add_executable(${PROJECT_NAME})
pico_add_extra_outputs(${PROJECT_NAME})

pico_enable_stdio_uart(${PROJECT_NAME} 0)
pico_enable_stdio_usb(${PROJECT_NAME} 1)

target_sources(${PROJECT_NAME} PRIVATE main.c)

# No pmd85pico here on purpose - the benchmark touches no bus pins, so it can
# be flashed with the card wired to the PMD 85 without doing anything to it.
target_link_libraries(${PROJECT_NAME} PRIVATE
        pico_stdlib
        pico_multicore
        hardware_dma
        hardware_xip_cache
        )
