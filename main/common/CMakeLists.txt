# Code shared by every image (Boot, App, App_linker, SPI_Mode_Master).

# runtime_init_clocks() with the behaviour of the former
# patches/001_pico-sdk_watchdog.patch, see w55_clock_init.c and the compile
# definitions in the top-level CMakeLists.txt.
add_library(COMMON_SDK_RUNTIME_FILES INTERFACE)

target_sources(COMMON_SDK_RUNTIME_FILES INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/w55_clock_init.c
        )

target_link_libraries(COMMON_SDK_RUNTIME_FILES INTERFACE
        pico_runtime_init
        hardware_clocks
        hardware_pll
        hardware_vreg
        hardware_watchdog
        hardware_xosc
        )
