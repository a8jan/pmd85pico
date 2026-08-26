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

# Split-strobe handling. 0 = every read reaches core 1 twice and destructive
# reads de-duplicate in software; 1 = PIO uses FI2 to fire on the runt only,
# so core 1 sees one cycle per read and gets ~688ns instead of ~216ns.
# See the PMD85_FI2_FILTER block in pmd85pico.h.
set(PMD85_FI2_FILTER 1 CACHE STRING "Filter the split read strobe in PIO")

target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROM_FILE="${CMAKE_CURRENT_SOURCE_DIR}/rom.bin"
        PMD85_FI2_FILTER=${PMD85_FI2_FILTER})

target_link_libraries(${PROJECT_NAME} PRIVATE
        pmd85pico
        pico_multicore
        pico_stdlib
        )
