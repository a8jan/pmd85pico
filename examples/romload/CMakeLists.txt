set(PROJECT_NAME pmd85pico_romload)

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

# The bootable module image. Override with -DROMLOAD_ROM=/path/to/image
# Not a CACHE entry: a cached default is frozen at first configure, so
# renaming the image would be silently ignored. -DROMLOAD_ROM=... still works.
if(NOT ROMLOAD_ROM)
    set(ROMLOAD_ROM "${CMAKE_CURRENT_SOURCE_DIR}/romload.rmm")
endif()

if(NOT EXISTS "${ROMLOAD_ROM}")
    message(FATAL_ERROR "ROM image not found: ${ROMLOAD_ROM}\n"
            "tools/mkstub.py regenerates the placeholder.")
endif()

# The image is linked into RAM (see rom.S), and a v3 module is 32KB anyway.
file(SIZE "${ROMLOAD_ROM}" ROMLOAD_ROM_SIZE)
if(ROMLOAD_ROM_SIZE GREATER 32768)
    message(WARNING "${ROMLOAD_ROM} is ${ROMLOAD_ROM_SIZE} bytes - a ROM module page "
            "is 32768. Use examples/mrm for anything larger.")
else()
    message(STATUS "Boot ROM image: ${ROMLOAD_ROM_SIZE} bytes")
endif()

set_source_files_properties(rom.S PROPERTIES OBJECT_DEPENDS ${ROMLOAD_ROM})

# Split-strobe handling. 0 = every read reaches core 1 twice and destructive
# reads de-duplicate in software; 1 = PIO uses FI2 to fire on the runt only,
# so core 1 sees one cycle per read and gets ~688ns instead of ~216ns.
# See the PMD85_FI2_FILTER block in pmd85pico.h.
set(PMD85_FI2_FILTER 1 CACHE STRING "Filter the split read strobe in PIO")

# Console output. OFF by default: every printf goes out the same CDC endpoint
# pipe uses, so with this on the byte stream is no longer transparent.
set(ROMLOAD_VERBOSE 0 CACHE STRING "Print status to the CDC port (breaks transparency)")

# The DriveWire side of the ROM loader. These match the emulator's BeckerPort
# implementation; change them only to match a different server.
#   BLOCK  bytes per OP_READ. The server answers with exactly this many.
#   DRIVE  the device slot the ROM image is mounted on.
# BLOCK is also the ROM module page size, so it should stay 32768.
set(ROMLOAD_BLOCK 32768 CACHE STRING "DriveWire block size in bytes")
set(ROMLOAD_DRIVE 3     CACHE STRING "DriveWire device slot carrying the ROM image")

# How many 32KB pages can hold real content at once. Pages that are entirely
# one byte cost nothing, so a 512KB MegaROM fits as long as no more than this
# many of its sixteen pages have content in them. Raising it past what SRAM
# holds fails at link time.
set(ROMLOAD_SLOTS 12 CACHE STRING "RAM slots for pages with content")

target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROM_FILE="${ROMLOAD_ROM}"
        ROMLOAD_VERBOSE=${ROMLOAD_VERBOSE}
        ROMLOAD_BLOCK=${ROMLOAD_BLOCK}
        ROMLOAD_DRIVE=${ROMLOAD_DRIVE}
        ROMLOAD_SLOTS=${ROMLOAD_SLOTS}
        PMD85_FI2_FILTER=${PMD85_FI2_FILTER})

target_link_libraries(${PROJECT_NAME} PRIVATE
        pmd85pico
        pico_multicore
        pico_stdlib
        )
