set(PROJECT_NAME pmd85pico_mrm)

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

# The image to serve. Override with -DMRM_ROM=/path/to/image.bin
# Not a CACHE entry: a cached default is frozen at first configure, so
# renaming the image would be silently ignored. -DMRM_ROM=... still works.
if(NOT MRM_ROM)
    set(MRM_ROM "${CMAKE_CURRENT_SOURCE_DIR}/rom.bin")
endif()

if(NOT EXISTS "${MRM_ROM}")
    message(FATAL_ERROR "ROM image not found: ${MRM_ROM}\n"
            "Put an image at examples/mrm/rom.bin, or pass -DMRM_ROM=<path>.\n"
            "tools/mkpattern.py generates a test pattern image.")
endif()

# The image now stays in flash (see rom.S), so the limit is the Pico 2's 4MB
# less the firmware rather than the 520KB of SRAM. Leave generous headroom.
file(SIZE "${MRM_ROM}" MRM_ROM_SIZE)
math(EXPR MRM_ROM_PAGES "(${MRM_ROM_SIZE} + 32767) / 32768")
if(MRM_ROM_SIZE GREATER 3670016)
    message(WARNING
            "${MRM_ROM} is ${MRM_ROM_SIZE} bytes (${MRM_ROM_PAGES} pages).\n"
            "That leaves little of the Pico 2's 4MB flash for the firmware.")
else()
    message(STATUS "Mega ROM image: ${MRM_ROM_SIZE} bytes, ${MRM_ROM_PAGES} pages")
endif()

# Rebuild when the image changes, and tell the assembler where to find it.
set_source_files_properties(rom.S PROPERTIES OBJECT_DEPENDS ${MRM_ROM})

# Bus-path instrumentation. Cheap but not free - a few cycles of the ~47 in
# the read budget. Set to 0 once the prefetch numbers are believed.
set(MRM_INSTRUMENT 1 CACHE STRING "Count prefetch misses on the bus path")

# Record which I/O ports the machine touches, ours or not. /IOR and /IOW arrive
# undecoded, so this sees every cycle in the system - useful for working out
# what misbehaving software is actually talking to.
set(MRM_PORT_LOG 1 CACHE STRING "Capture every I/O port touched")

# Split-strobe handling. 0 = every read reaches core 1 twice and destructive
# reads de-duplicate in software; 1 = PIO uses FI2 to fire on the runt only,
# so core 1 sees one cycle per read and gets ~688ns instead of ~216ns.
# See the PMD85_FI2_FILTER block in pmd85pico.h.
set(PMD85_FI2_FILTER 1 CACHE STRING "Filter the split read strobe in PIO")

target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROM_FILE="${MRM_ROM}"
        MRM_INSTRUMENT=${MRM_INSTRUMENT}
        MRM_PORT_LOG=${MRM_PORT_LOG}
        PMD85_FI2_FILTER=${PMD85_FI2_FILTER})

target_link_libraries(${PROJECT_NAME} PRIVATE
        pmd85pico
        pico_multicore
        pico_stdlib
        )
