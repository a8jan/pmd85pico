set(PROJECT_NAME pmd85pico_fifo_read_dedupe)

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
        )

# Split-strobe handling. 0 = every read reaches core 1 twice and destructive
# reads de-duplicate in software; 1 = PIO uses FI2 to fire on the runt only,
# so core 1 sees one cycle per read and gets ~688ns instead of ~216ns.
# See the PMD85_FI2_FILTER block in pmd85pico.h.
set(PMD85_FI2_FILTER 0 CACHE STRING "MUST be 0 here - this example demonstrates software de-duplication")

target_compile_definitions(${PROJECT_NAME} PRIVATE
        PMD85_FI2_FILTER=${PMD85_FI2_FILTER})

target_link_libraries(${PROJECT_NAME} PRIVATE
        pmd85pico
        pico_multicore
        pico_stdlib
        )
