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
set(PICO_BOARD pico2_w CACHE STRING "Board type")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# cmake version
cmake_minimum_required(VERSION 3.13)

# include the sdk.cmake file
include(pico_sdk_import.cmake)

# give the project a name (anything you want)
project(worker C CXX ASM)

# initialize the sdk
pico_sdk_init()

add_executable(worker worker.c)

target_include_directories(worker PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_include_directories(worker PRIVATE ${CMAKE_CURRENT_LIST_DIR}/WiFi)
target_include_directories(worker PRIVATE ${CMAKE_CURRENT_LIST_DIR}/DVI)

# WiFi chip SPI clock = sys_clk / (div * 2); div 3 keeps it at 50 MHz with a 300 MHz CPU
target_compile_definitions(worker PRIVATE CYW43_PIO_CLOCK_DIV_INT=3)

# must match with executable naime
target_link_libraries(  worker
                        PRIVATE
                        pico_stdlib
                        pico_bootsel_via_double_reset
                        pico_cyw43_arch_lwip_threadsafe_background
                        pico_multicore
                        pico_mem_ops
                        hardware_pio
                        hardware_dma
                        hardware_vreg
                        hardware_clocks
                        hardware_adc
                        hardware_sync
                        )

# must match with executable name
pico_add_extra_outputs(worker)
