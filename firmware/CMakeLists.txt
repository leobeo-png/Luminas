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

project(luminas C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

set(LUM_SRCS
    main.c
    touch.c
    leds.c
    ws2812_pio.c
    redboard_hid.c
    redboard_hid_leds.c
    lzfx.c
    usb_descriptors.c
    air.c
)

add_executable(luminas ${LUM_SRCS})
pico_generate_pio_header(luminas ${CMAKE_CURRENT_LIST_DIR}/ws2812b.pio)

pico_set_program_name(luminas "luminas")
pico_set_program_version(luminas "0.2")

# USB stdio must stay off: usb_descriptors.c brings our own USB descriptors
pico_enable_stdio_uart(luminas 0)
pico_enable_stdio_usb(luminas 0)

target_link_libraries(luminas
        pico_stdlib pico_multicore pico_unique_id pico_bootrom
        hardware_i2c hardware_pio hardware_dma hardware_adc hardware_clocks hardware_watchdog
        tinyusb_device)

# For tusb_config.h, which TinyUSB includes
target_include_directories(luminas PRIVATE ${CMAKE_CURRENT_LIST_DIR})

# Strict warnings on our own files only; the SDK doesn't build with -Werror
set_source_files_properties(${LUM_SRCS}
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")

pico_add_extra_outputs(luminas)
