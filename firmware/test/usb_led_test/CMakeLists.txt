# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(usb_led_test C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Shared firmware sources (firmware/src)
set(LUM_SRC ${CMAKE_CURRENT_LIST_DIR}/../../src)

# Add executable. Default name is the project name, version 0.1

add_executable(usb_led_test
    main.c
    touch_raw.c
    led_selftest.c
    ${LUM_SRC}/usb/usb_descriptors.c
    ${LUM_SRC}/app/redboard_hid.c
    ${LUM_SRC}/app/redboard_hid_leds.c
    ${LUM_SRC}/app/lzfx.c
    ${LUM_SRC}/svc/leds.c
    ${LUM_SRC}/hal/ws2812_pio.c)

pico_generate_pio_header(usb_led_test ${LUM_SRC}/hal/ws2812b.pio)

pico_set_program_name(usb_led_test "usb_led_test")
pico_set_program_version(usb_led_test "0.1")

# USB stdio must stay off: this project brings its own USB descriptors
pico_enable_stdio_uart(usb_led_test 0)
pico_enable_stdio_usb(usb_led_test 0)

# Add the standard library to the build
target_link_libraries(usb_led_test
        pico_stdlib pico_multicore pico_unique_id pico_bootrom
        hardware_i2c hardware_pio hardware_dma hardware_adc hardware_clocks
        tinyusb_device)

# Add the standard include files to the build
target_include_directories(usb_led_test PRIVATE
        ${LUM_SRC}          # "app/redboard_hid.h"
        ${LUM_SRC}/usb      # tusb_config.h, included by TinyUSB
)

set_source_files_properties(main.c touch_raw.c led_selftest.c ${LUM_SRC}/usb/usb_descriptors.c
    ${LUM_SRC}/app/redboard_hid.c
    ${LUM_SRC}/app/redboard_hid_leds.c ${LUM_SRC}/app/lzfx.c
    ${LUM_SRC}/svc/leds.c ${LUM_SRC}/hal/ws2812_pio.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")

pico_add_extra_outputs(usb_led_test)

