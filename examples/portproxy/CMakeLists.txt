set(PROJECT_NAME pmd85pico_portproxy)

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

# The bootable module image. Override with -DPROXY_ROM=/path/to/image
# Not a CACHE entry: a cached default is frozen at first configure, so
# renaming the image would be silently ignored. -DPROXY_ROM=... still works.
if(NOT PROXY_ROM)
    set(PROXY_ROM "${CMAKE_CURRENT_SOURCE_DIR}/proxy.rmm")
endif()

if(NOT EXISTS "${PROXY_ROM}")
    message(FATAL_ERROR "ROM image not found: ${PROXY_ROM}\n"
            "tools/mkstub.py regenerates the placeholder.")
endif()

# The image is linked into RAM (see rom.S), and a v3 module is 32KB anyway.
file(SIZE "${PROXY_ROM}" PROXY_ROM_SIZE)
if(PROXY_ROM_SIZE GREATER 32768)
    message(WARNING "${PROXY_ROM} is ${PROXY_ROM_SIZE} bytes - a ROM module page "
            "is 32768. Use examples/mrm for anything larger.")
else()
    message(STATUS "Terminal ROM image: ${PROXY_ROM_SIZE} bytes")
endif()

set_source_files_properties(rom.S PROPERTIES OBJECT_DEPENDS ${PROXY_ROM})

# Split-strobe handling. 0 = every read reaches core 1 twice and destructive
# reads de-duplicate in software; 1 = PIO uses FI2 to fire on the runt only,
# so core 1 sees one cycle per read and gets ~688ns instead of ~216ns.
# See the PMD85_FI2_FILTER block in pmd85pico.h.
set(PMD85_FI2_FILTER 1 CACHE STRING "Filter the split read strobe in PIO")

# Console output. OFF by default: every printf goes out the same CDC endpoint
# the proxy uses, so with this on the byte stream is no longer transparent.
set(PROXY_VERBOSE 0 CACHE STRING "Print status to the CDC port (breaks transparency)")

target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROM_FILE="${PROXY_ROM}"
        PROXY_VERBOSE=${PROXY_VERBOSE}
        PMD85_FI2_FILTER=${PMD85_FI2_FILTER})

target_link_libraries(${PROJECT_NAME} PRIVATE
        pmd85pico
        pico_multicore
        pico_stdlib
        )
