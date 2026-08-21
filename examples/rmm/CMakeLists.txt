set(PROJECT_NAME pmd85pico_rmm)

cmake_minimum_required(VERSION 3.13...3.27)
include(pico_sdk_import.cmake)
project(${PROJECT_NAME} C CXX ASM)
pico_sdk_init()

add_executable(${PROJECT_NAME})
pico_add_extra_outputs(${PROJECT_NAME})

pico_enable_stdio_uart(${PROJECT_NAME} 0)
pico_enable_stdio_usb(${PROJECT_NAME} 1)

add_subdirectory(../.. pmd85pico)

target_sources(${PROJECT_NAME} PRIVATE
        main.c
        rom.S
        )

# Rebuild when the image changes, and tell the assembler where to find it.
set_source_files_properties(rom.S PROPERTIES
        OBJECT_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/rom.bin)

target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROM_FILE="${CMAKE_CURRENT_SOURCE_DIR}/rom.bin")

target_link_libraries(${PROJECT_NAME} PRIVATE
        pmd85pico
        pico_multicore
        pico_stdlib
        )
