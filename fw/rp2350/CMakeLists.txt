# Beam RP2350B firmware (Pico SDK >= 2.1).
#   cmake -B build -DPICO_SDK_PATH=<sdk> -DPICO_TOOLCHAIN_PATH=<arm-none-eabi bin/..> -DPICO_PLATFORM=rp2350-arm-s
#   cmake --build build -j
# Output: build/beam_rp2350.uf2 (service USB, BOOTSEL) and .bin (A/B update over the ESP32 link).
cmake_minimum_required(VERSION 3.13)

set(PICO_PLATFORM rp2350-arm-s CACHE STRING "")
set(PICO_BOARD none CACHE STRING "")          # MAIN board: no board header, pins in include/pin_config.h
include(pico_sdk_import.cmake)
project(beam_rp2350 C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

set(COMMON ${CMAKE_CURRENT_LIST_DIR}/../common)

add_executable(beam_rp2350
    src/main.c
    src/app.c
    src/audio.c
    src/array_drive.c
    src/i2s_in.c
    src/motors.c
    src/links.c
    src/ota.c
    ${COMMON}/dsp/beam_dsp.c
    ${COMMON}/proto/beam_link.c
    ${COMMON}/motion/beam_accel.c
    ${COMMON}/motion/beam_axis.c
    ${COMMON}/motion/beam_foc.c
    ${COMMON}/motion/beam_motion.c
)
target_include_directories(beam_rp2350 PRIVATE
    src ${COMMON}/board ${COMMON}/dsp ${COMMON}/proto ${COMMON}/motion)
target_compile_options(beam_rp2350 PRIVATE -Wall -Wextra -Wno-unused-parameter -O2 -ffast-math)
target_compile_definitions(beam_rp2350 PRIVATE
    PICO_FLASH_SIZE_BYTES=16777216          # W25Q128 on MAIN (confirm)
    PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64
    PICO_STACK_SIZE=0x1000
    PICO_CORE1_STACK_SIZE=0x1000
)

pico_generate_pio_header(beam_rp2350 ${CMAKE_CURRENT_LIST_DIR}/src/polar_leg.pio)
pico_generate_pio_header(beam_rp2350 ${CMAKE_CURRENT_LIST_DIR}/src/i2s_slave_rx.pio)
pico_generate_pio_header(beam_rp2350 ${CMAKE_CURRENT_LIST_DIR}/src/tle5012_ssc.pio)
pico_generate_pio_header(beam_rp2350 ${CMAKE_CURRENT_LIST_DIR}/src/ws2812.pio)

target_link_libraries(beam_rp2350
    pico_stdlib pico_multicore pico_sha256 pico_bootrom
    hardware_pio hardware_dma hardware_pwm hardware_adc hardware_i2c hardware_uart
    hardware_flash hardware_watchdog hardware_sync)

# Everything runs from SRAM: flash erase/program for OTA and config never stalls the audio core.
pico_set_binary_type(beam_rp2350 copy_to_ram)
pico_enable_stdio_usb(beam_rp2350 0)
pico_enable_stdio_uart(beam_rp2350 0)

# A/B partition table embedded in the image (first flash via BOOTSEL writes it; picotool required).
option(BEAM_EMBED_PT "Embed the A/B partition table" ON)
if (BEAM_EMBED_PT)
    pico_embed_pt_in_binary(beam_rp2350 ${CMAKE_CURRENT_LIST_DIR}/partitions.json)
endif()
pico_add_extra_outputs(beam_rp2350)
