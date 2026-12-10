cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME G431_FOC)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/dependencies.cmake")
gb4310_dependencies(tinyusb clight)
message(STATUS "Clight framework: ${CL_ROOT}")
set(CL_API_CONFIG "${CL_ROOT}/config/clight/boards/g431_foc.yaml")
set(CL_STM32_CHIP_CONFIG_DIR "${CL_ROOT}/bsp/chip/stm32/boards/g431_foc")
include("${CL_ROOT}/cmake/clight_stm32.cmake")

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
option(GB4310_MUSIC_TEST "Build the USB-triggered motor tone bench firmware" OFF)
if(GB4310_MUSIC_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GB4310_MUSIC_TEST=1)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../projects/music")
endif()

set(DIRECT_MIT_PROFILE_LABEL "gb4310-foc" CACHE STRING "Unselected build identity")
set(BUILD_INFO_HEADER ${CMAKE_BINARY_DIR}/generated/BuildInfo.hpp)
add_custom_target(generate_build_info ALL
    COMMAND ${CMAKE_COMMAND}
        -DPROJECT_SOURCE_DIR=${CMAKE_SOURCE_DIR}
        -DPROFILE_LABEL=${DIRECT_MIT_PROFILE_LABEL}
        -DOUTPUT_FILE=${BUILD_INFO_HEADER}
        -P ${CMAKE_SOURCE_DIR}/cmake/generate_build_info.cmake
    BYPRODUCTS ${BUILD_INFO_HEADER}
    COMMENT "Generating build information"
)
add_dependencies(${CMAKE_PROJECT_NAME} generate_build_info)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
clight_add_stm32_library(clight_stm32)

# TinyUSB Configuration
set(TINYUSB_DIR "${G4_TINYUSB}")
target_include_directories(clight_stm32 SYSTEM PUBLIC "${TINYUSB_DIR}/src")
target_compile_definitions(clight_stm32 PUBLIC BSP_USB_CDC_ENABLED=1)
message(STATUS "Clight USB CDC enabled with the shared TinyUSB checkout")
set(TINYUSB_THIRD_PARTY_SRC
    ${TINYUSB_DIR}/src/tusb.c
    ${TINYUSB_DIR}/src/common/tusb_fifo.c
    ${TINYUSB_DIR}/src/device/usbd.c
    ${TINYUSB_DIR}/src/device/usbd_control.c
    ${TINYUSB_DIR}/src/class/cdc/cdc_device.c
    ${TINYUSB_DIR}/src/portable/st/stm32_fsdev/fsdev_common.c
    ${TINYUSB_DIR}/src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c
)
set(TINYUSB_LOCAL_SRC
    ${CMAKE_SOURCE_DIR}/Core/Src/tinyusb/usb_descriptors.c
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

file(GLOB_RECURSE USER_SOURCES
    ${CMAKE_SOURCE_DIR}/Source/Src/*.c
    ${CMAKE_SOURCE_DIR}/Source/Src/*.cpp
    ${CMAKE_SOURCE_DIR}/Bsp/*.c
    ${CMAKE_SOURCE_DIR}/Bsp/*.cpp
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${USER_SOURCES}
    ${TINYUSB_LOCAL_SRC}
)

add_library(tinyusb_third_party OBJECT ${TINYUSB_THIRD_PARTY_SRC})
target_include_directories(tinyusb_third_party SYSTEM PRIVATE
    ${TINYUSB_DIR}/src
)
target_compile_options(tinyusb_third_party PRIVATE -w)
target_link_libraries(tinyusb_third_party PRIVATE stm32cubemx)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE $<TARGET_OBJECTS:tinyusb_third_party>)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_BINARY_DIR}/generated
    ${CMAKE_SOURCE_DIR}/Source/Inc
    ${CMAKE_SOURCE_DIR}/Bsp
    ${CL_ROOT}
    ${CL_ROOT}/bsp/interface
    # Generated Clight API headers live in THIS project's build tree
    # (clight_stm32.cmake: CL_API_OUT_ROOT), not in the shared framework checkout.
    ${CL_API_OUT_ROOT}/bsp/api
    ${CMAKE_SOURCE_DIR}/Core/Src/tinyusb
)
target_include_directories(${CMAKE_PROJECT_NAME} SYSTEM PRIVATE
    ${TINYUSB_DIR}/src
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    clight_stm32

    # Add user defined libraries
)

# Add custom target to generate binary file from elf
add_custom_command(
    TARGET ${CMAKE_PROJECT_NAME}
    POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating binary file"
)

# 可选：如果你还想生成 hex 文件
add_custom_command(
    TARGET ${CMAKE_PROJECT_NAME}
    POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating hex file"
)
