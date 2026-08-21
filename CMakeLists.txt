if (NOT PICO_RP2350)
        message(FATAL_ERROR "pmd85pico requires a Raspberry Pi Pico 2 (set PICO_PLATFORM=rp2350)")
endif ()

add_library(pmd85pico INTERFACE)

target_include_directories(pmd85pico INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

target_sources(pmd85pico INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/pmd85pico2.c)

target_link_libraries(pmd85pico INTERFACE hardware_adc hardware_pio pico_stdlib)

pico_generate_pio_header(pmd85pico ${CMAKE_CURRENT_SOURCE_DIR}/pmd85pico2.pio)
