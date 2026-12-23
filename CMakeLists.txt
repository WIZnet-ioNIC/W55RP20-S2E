# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Optional: the VS Code block above always selects the extension's SDK, a
# different Pico SDK 2.2.0 can be given with W55_PICO_SDK_PATH. A modified SDK
# (e.g. with patches/001 applied) builds the same images, see
# main/common/w55_clock_init.c.
set(W55_PICO_SDK_PATH "" CACHE PATH "Pico SDK 2.2.0 to build with (overrides the VS Code extension SDK)")
if(W55_PICO_SDK_PATH)
    set(PICO_SDK_PATH ${W55_PICO_SDK_PATH})
endif()


# CMake minimum required version
cmake_minimum_required(VERSION 3.12)

# Pull in SDK (must be before project)
if(NOT DEFINED PICO_SDK_PATH)
    set(PICO_SDK_PATH ${CMAKE_SOURCE_DIR}/libraries/pico-sdk)
    message(STATUS "PICO_SDK_PATH = ${PICO_SDK_PATH}")
endif()
include(pico_sdk_import.cmake)

# Pull in FreeRTOS (must be before project)
if(NOT DEFINED FREERTOS_KERNEL_PATH)
set(FREERTOS_KERNEL_PATH ${CMAKE_SOURCE_DIR}/libraries/FreeRTOS-Kernel)
    message(STATUS "FREERTOS_KERNEL_PATH = ${FREERTOS_KERNEL_PATH}")
endif()
include(FreeRTOS_Kernel_import.cmake)

# Set project name
set(PROJECT_NAME RP2040-HAT-FREERTOS-C)

# Set project informations
project(${PROJECT_NAME} C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

if (PICO_SDK_VERSION_STRING VERSION_LESS "1.3.0")
    message(FATAL_ERROR "Raspberry Pi Pico SDK version 1.3.0 (or later) required. Your version is ${PICO_SDK_VERSION_STRING}")
endif()

# T-0805: w55_check_iolibrary() (ioLibrary v3.3.0 without a patch, used below)
include(${CMAKE_SOURCE_DIR}/port/common/pico_sdk_check.cmake)

# Initialize the SDK
pico_sdk_init()

# Set ethernet chip
#set(BOARD_NAME WIZ5XXSR_RP)
set(BOARD_NAME W55RP20_S2E)
#set(BOARD_NAME W232N)
#set(BOARD_NAME IP20)
#set(BOARD_NAME PLATYPUS_S2E)

if(${BOARD_NAME} STREQUAL WIZ5XXSR_RP)
    set(WIZCHIP W5100S)
    add_definitions(-D_WIZCHIP_=W5100S)
    add_definitions(-DDEVICE_BOARD_NAME=WIZ5XXSR_RP)
elseif(${BOARD_NAME} STREQUAL W55RP20_S2E)
    set(WIZNET_CHIP W5500)
    add_definitions(-D_WIZCHIP_=W5500)
    add_definitions(-DDEVICE_BOARD_NAME=W55RP20_S2E)
elseif(${BOARD_NAME} STREQUAL W232N)
    set(WIZNET_CHIP W5500)
    add_definitions(-D_WIZCHIP_=W5500)
    add_definitions(-DDEVICE_BOARD_NAME=W232N)
elseif(${BOARD_NAME} STREQUAL IP20)
    set(WIZNET_CHIP W5500)
    add_definitions(-D_WIZCHIP_=W5500)
    add_definitions(-DDEVICE_BOARD_NAME=IP20)
elseif(${BOARD_NAME} STREQUAL PLATYPUS_S2E)
    set(WIZNET_CHIP W5500)
    add_definitions(-D_WIZCHIP_=W5500)
    add_definitions(-DDEVICE_BOARD_NAME=PLATYPUS_S2E)
else()
    message(FATAL_ERROR "BOARD_NAME is wrong = ${BOARD_NAME}")
endif()

# ioLibrary v3.3.0 ends the wait for a socket command after WIZCHIP_WAIT_LIMIT reads (SOCKERR_CHIPTIMEOUT), which the
# product doesn't handle. 0: no limit, as before v3.3.0 (a W5500 that stops answering is handled by the watchdog).
add_definitions(-DWIZCHIP_WAIT_LIMIT=0)
# DHCP retransmission of ioLibrary v3.3.0 (default 4, 8, 16 s backoff, given up after about 31 s): a fixed 10 s, one
# retransmission, given up after about 22 s, so a DHCP attempt fails after the same time as before v3.3.0 (the App gives
# up after about 66 s, the Boot falls back to the static address after about 88 s)
add_definitions(-DDHCP_WAIT_TIME=10 -DDHCP_MAX_WAIT_TIME=10 -DMAX_DHCP_RETRY=1)


#if(${WIZNET_CHIP} STREQUAL W5100S)
#    add_definitions(-D_WIZCHIP_=W5100S)
#elseif(${WIZNET_CHIP} STREQUAL W5500)
#    add_definitions(-D_WIZCHIP_=W5500)
#elseif(${WIZNET_CHIP} STREQUAL W55RP20)
#    add_definitions(-D_WIZCHIP_=W5500)
#    add_definitions(-D_CHIP_=W55RP20)
#else()
#    message(FATAL_ERROR "WIZNET_CHIP is wrong = ${WIZNET_CHIP}")
#endif()

message(STATUS "BOARD_NAME = ${BOARD_NAME}")
message(STATUS "WIZNET_CHIP = ${WIZNET_CHIP}")

# Set the project root directory if it's not already defined, as may happen if
# the tests folder is included directly by a parent project, without including
# the top level CMakeLists.txt.
#if(NOT DEFINED FREERTOS_DIR)
#    set(FREERTOS_DIR ${CMAKE_SOURCE_DIR}/libraries/FreeRTOS-Kernel)
#    message(STATUS "FREERTOS_DIR = ${FREERTOS_DIR}")
#endif()

if(NOT DEFINED WIZNET_DIR)
    set(WIZNET_DIR ${CMAKE_SOURCE_DIR}/libraries/ioLibrary_Driver)
    message(STATUS "WIZNET_DIR = ${WIZNET_DIR}")
endif()
# T-0805: the socket.c actually built must be the one of ioLibrary v3.3.0 (port/common/pico_sdk_check.cmake)
w55_check_iolibrary(${WIZNET_DIR})

if(NOT DEFINED AWS_SDK_DIR)
    set(AWS_SDK_DIR ${CMAKE_SOURCE_DIR}/libraries/aws-iot-device-sdk-embedded-C)
    message(STATUS "AWS_SDK_DIR = ${AWS_SDK_DIR}")
endif()

if(NOT DEFINED MBEDTLS_DIR)
    set(MBEDTLS_DIR ${CMAKE_SOURCE_DIR}/libraries/mbedtls)
    message(STATUS "MBEDTLS_DIR = ${MBEDTLS_DIR}")
endif()

if(NOT DEFINED BOOT_PORT_DIR)
    set(BOOT_PORT_DIR ${CMAKE_SOURCE_DIR}/port/boot)
    message(STATUS "BOOT_PORT_DIR = ${BOOT_PORT_DIR}")
endif()

if(NOT DEFINED APP_PORT_DIR)
    set(APP_PORT_DIR ${CMAKE_SOURCE_DIR}/port/app)
    message(STATUS "APP_PORT_DIR = ${APP_PORT_DIR}")
endif()

# Mbed TLS 4.1.2 LTS with TF-PSA-Crypto 1.1.2 (libraries/mbedtls, recursive submodules)
# Turn off mbedtls test mode (one cache value for Mbed TLS and TF-PSA-Crypto)
set(ENABLE_PROGRAMS OFF CACHE BOOL "Build mbedtls programs")
set(ENABLE_TESTING OFF CACHE BOOL "Build mbedtls testing")
# The 4.x git tags contain no generated sources (error.c, version_features.c, driver
# wrappers, config checks). They are generated into the build directory, the
# submodule stays clean. Forced: Mbed TLS turns it OFF by default on a Windows host.
set(GEN_FILES ON CACHE BOOL "Generate the Mbed TLS / TF-PSA-Crypto sources (the 4.x git tags ship none)" FORCE)

# Configure-time check of the generator prerequisites, instead of a failure in the
# middle of the build
set(W55_MBEDTLS_FIX_HINT "Run 'git submodule update --init --recursive libraries/mbedtls' at the repository root")
foreach(w55_fw ${MBEDTLS_DIR}/framework ${MBEDTLS_DIR}/tf-psa-crypto ${MBEDTLS_DIR}/tf-psa-crypto/framework)
    if(NOT EXISTS ${w55_fw}/CMakeLists.txt)
        message(FATAL_ERROR "Mbed TLS: ${w55_fw} is missing or empty. ${W55_MBEDTLS_FIX_HINT}")
    endif()
endforeach()
file(STRINGS ${MBEDTLS_DIR}/include/mbedtls/build_info.h W55_MBEDTLS_VERSION REGEX "^#define MBEDTLS_VERSION_STRING +\"")
string(REGEX REPLACE ".*\"(.*)\".*" "\\1" W55_MBEDTLS_VERSION "${W55_MBEDTLS_VERSION}")
if(NOT W55_MBEDTLS_VERSION MATCHES "^4\\.1\\.")
    message(FATAL_ERROR "Mbed TLS: ${MBEDTLS_DIR} is version '${W55_MBEDTLS_VERSION}', but port/app/mbedtls/inc/SSLConfig.h and PSACryptoConfig.h are written for 4.1.x LTS (v4.1.2). ${W55_MBEDTLS_FIX_HINT}")
endif()
message(STATUS "Mbed TLS version = ${W55_MBEDTLS_VERSION}")
find_package(Python3 3.8 COMPONENTS Interpreter)
if(NOT Python3_Interpreter_FOUND)
    message(FATAL_ERROR "Mbed TLS: Python 3.8 or later is required to generate the sources. Pass -DPython3_EXECUTABLE=<path to python>.")
endif()
execute_process(COMMAND ${Python3_EXECUTABLE} -c "import jinja2, jsonschema"
                RESULT_VARIABLE W55_PY_MODULES_RESULT OUTPUT_QUIET ERROR_QUIET)
if(NOT W55_PY_MODULES_RESULT EQUAL 0)
    message(FATAL_ERROR "Mbed TLS: ${Python3_EXECUTABLE} has no Jinja2 / jsonschema (needed by generate_driver_wrappers.py). "
                        "Install them with '${Python3_EXECUTABLE} -m pip install -r ${MBEDTLS_DIR}/scripts/driver.requirements.txt' "
                        "(a virtual environment is recommended), or pass -DPython3_EXECUTABLE=<python with these modules>. "
                        "Delete Python3_EXECUTABLE from the cache when it was found automatically.")
endif()
find_package(Perl)
if(PERL_FOUND)
    # The scripts get native paths from CMake, the Perl must be able to open them
    execute_process(COMMAND ${PERL_EXECUTABLE} -e "exit((-r $ARGV[0]) ? 0 : 1)" ${MBEDTLS_DIR}/scripts/generate_errors.pl
                    RESULT_VARIABLE W55_PERL_RESULT OUTPUT_QUIET ERROR_QUIET)
endif()
if(NOT PERL_FOUND OR NOT W55_PERL_RESULT EQUAL 0)
    message(FATAL_ERROR "Mbed TLS: a working Perl is required to generate error.c and version_features.c (found: '${PERL_EXECUTABLE}'). "
                        "Install Perl (e.g. Strawberry Perl) or pass -DPERL_EXECUTABLE=\"C:/Program Files/Git/usr/bin/perl.exe\".")
endif()

# Complete configurations: TLS / X.509 options and cryptography / platform options.
# Global, so that every file which includes a Mbed TLS header sees the same configuration.
add_definitions(-DMBEDTLS_CONFIG_FILE="${APP_PORT_DIR}/mbedtls/inc/SSLConfig.h")
add_definitions(-DTF_PSA_CRYPTO_CONFIG_FILE="${APP_PORT_DIR}/mbedtls/inc/PSACryptoConfig.h")
add_definitions(-DSET_TRUSTED_CERT_IN_SAMPLES)
add_definitions(-DPICO_USE_FASTEST_SUPPORTED_CLOCK=1)
add_definitions(-DPICO_FLASH_SPI_CLKDIV=4)

# Q-08 (C), T-0805: replaces patches/001_pico-sdk_watchdog.patch. Defined for
# every target so that the SDK sources (xosc.c, runtime_init_clocks.c) built
# inside each image see them. runtime_init_clocks() itself, with the XOSC
# start-up of this delay, is provided by main/common/w55_clock_init.c
# (COMMON_SDK_RUNTIME_FILES), which every image must link.
add_compile_definitions(PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64)
add_compile_definitions(PICO_RUNTIME_NO_INIT_CLOCKS=1)

# UART PIO Debug option - comment out to disable
#set(UART_PIO_DEBUG ON)  # Set to OFF or comment out this line to disable
if(UART_PIO_DEBUG)
    add_definitions(-DUART_PIO_DEBUG)
endif()

# D-16 (A), F-05: test-only security diagnostics on the debug UART (task stack
# watermarks, FreeRTOS and newlib heaps, TLS memory, reset cause, boot timing).
# Never enable it for a release image. port/app/CMakeLists.txt applies it to the
# App images only (App, App_linker), Boot is not changed. With the option OFF
# the images contain no diagnostics code.
option(ENABLE_SECURITY_DIAGNOSTICS "Test-only security diagnostics in the App images, not for release" OFF)
set(SECURITY_DIAGNOSTICS_PERIOD_MS 10000 CACHE STRING "Report period of the security diagnostics in ms (>= 1000)")
if(ENABLE_SECURITY_DIAGNOSTICS)
    if(NOT SECURITY_DIAGNOSTICS_PERIOD_MS MATCHES "^[0-9]+$" OR SECURITY_DIAGNOSTICS_PERIOD_MS LESS 1000)
        message(FATAL_ERROR "SECURITY_DIAGNOSTICS_PERIOD_MS must be an integer >= 1000, got '${SECURITY_DIAGNOSTICS_PERIOD_MS}'")
    endif()
    message(WARNING "ENABLE_SECURITY_DIAGNOSTICS is ON: test-only App image, do not release it")
endif()

if(${BOARD_NAME} STREQUAL PLATYPUS_S2E)
    add_definitions(-DPICO_DEFAULT_UART_BAUD_RATE=115200)
else() 
    add_definitions(-DPICO_DEFAULT_UART_BAUD_RATE=921600)
endif()

# Set compile options
#add_compile_options(
#        -Wall
#        -Wno-format          # int != int32_t as far as the compiler is concerned because gcc has int32_t as long int
#        -Wno-unused-function # we have some for the docs that aren't called
#        -Wno-maybe-uninitialized
#        -O3
#        )

add_subdirectory(main)
# Add libraries in subdirectories
add_subdirectory(${CMAKE_SOURCE_DIR}/libraries)
add_subdirectory(${MBEDTLS_DIR})
add_subdirectory(${BOOT_PORT_DIR})
add_subdirectory(${APP_PORT_DIR})

## Automatically run html_to_c_header.py before build
add_custom_target(
    html_to_c_header
    COMMAND python ${CMAKE_SOURCE_DIR}/tools/html_to_c_header.py
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    COMMENT "Run html_to_c_header.py before build"
)

# Ensure Boot and App_linker depend on html_to_c_header
add_dependencies(Boot html_to_c_header)
add_dependencies(App_linker html_to_c_header)

## Automatically run merge_hex.py after build
add_custom_target(
    merge_hex ALL
    COMMAND python ${CMAKE_SOURCE_DIR}/tools/merge_hex.py
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    COMMENT "Run merge_hex.py after build"
)

# Ensure merge_hex runs after Boot and App_linker are built
add_dependencies(merge_hex Boot App_linker)

## Automatically run style/restyle.py after build
add_custom_target(
    restyle ALL
    COMMAND python ${CMAKE_SOURCE_DIR}/style/restyle.py
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    COMMENT "Run style/restyle.py after build"
)

# Ensure restyle runs after Boot and App_linker are built
add_dependencies(restyle Boot App_linker)

## Automatically run hex_to_uf2_converter.py after merge_hex
add_custom_target(
    hex_to_uf2_converter ALL
    COMMAND python ${CMAKE_SOURCE_DIR}/tools/hex_to_uf2_converter.py
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    COMMENT "Run hex_to_uf2_converter.py to create merged UF2 file"
)

# Ensure hex_to_uf2_converter runs after merge_hex is completed
add_dependencies(hex_to_uf2_converter merge_hex)
