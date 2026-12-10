cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
# STM32CubeMX generated symbols (macros)
set(MX_Defines_Syms
	USE_HAL_DRIVER
	STM32G431xx
    $<$<CONFIG:Debug>:DEBUG>
)

# STM32CubeMX generated include paths
set(MX_Include_Dirs
    ${CMAKE_SOURCE_DIR}/Core/Inc
    ${CMAKE_SOURCE_DIR}/USB_Device/App
    ${CMAKE_SOURCE_DIR}/USB_Device/Target
    ${G4_HAL}/Inc
    ${G4_HAL}/Inc/Legacy
    ${G4_ST_USB}/Core/Inc
    ${G4_ST_USB}/Class/CDC/Inc
    ${G4_DEVICE}/Include
    ${G4_CORE_INCLUDE}
)

# STM32CubeMX generated application sources
set(MX_Application_Src
    ${CMAKE_SOURCE_DIR}/USB_Device/App/usb_device.c
    ${CMAKE_SOURCE_DIR}/USB_Device/App/usbd_desc.c
    ${CMAKE_SOURCE_DIR}/USB_Device/App/usbd_cdc_if.c
    ${CMAKE_SOURCE_DIR}/USB_Device/Target/usbd_conf.c
    ${CMAKE_SOURCE_DIR}/Core/Src/main.c
    ${CMAKE_SOURCE_DIR}/Core/Src/gpio.c
    ${CMAKE_SOURCE_DIR}/Core/Src/adc.c
    ${CMAKE_SOURCE_DIR}/Core/Src/dma.c
    ${CMAKE_SOURCE_DIR}/Core/Src/fdcan.c
    ${CMAKE_SOURCE_DIR}/Core/Src/spi.c
    ${CMAKE_SOURCE_DIR}/Core/Src/tim.c
    ${CMAKE_SOURCE_DIR}/Core/Src/stm32g4xx_it.c
    ${CMAKE_SOURCE_DIR}/Core/Src/stm32g4xx_hal_msp.c
    ${CMAKE_SOURCE_DIR}/Core/Src/sysmem.c
    ${CMAKE_SOURCE_DIR}/Core/Src/syscalls.c
    ${CMAKE_SOURCE_DIR}/startup_stm32g431xx.s
)

# STM32 HAL/LL Drivers
set(STM32_Drivers_Src
    ${CMAKE_SOURCE_DIR}/Core/Src/system_stm32g4xx.c
    ${G4_HAL}/Src/stm32g4xx_hal_pcd.c
    ${G4_HAL}/Src/stm32g4xx_hal_pcd_ex.c
    ${G4_HAL}/Src/stm32g4xx_ll_usb.c
    ${G4_HAL}/Src/stm32g4xx_hal.c
    ${G4_HAL}/Src/stm32g4xx_hal_rcc.c
    ${G4_HAL}/Src/stm32g4xx_hal_rcc_ex.c
    ${G4_HAL}/Src/stm32g4xx_hal_flash.c
    ${G4_HAL}/Src/stm32g4xx_hal_flash_ex.c
    ${G4_HAL}/Src/stm32g4xx_hal_flash_ramfunc.c
    ${G4_HAL}/Src/stm32g4xx_hal_gpio.c
    ${G4_HAL}/Src/stm32g4xx_hal_exti.c
    ${G4_HAL}/Src/stm32g4xx_hal_dma.c
    ${G4_HAL}/Src/stm32g4xx_hal_dma_ex.c
    ${G4_HAL}/Src/stm32g4xx_hal_pwr.c
    ${G4_HAL}/Src/stm32g4xx_hal_pwr_ex.c
    ${G4_HAL}/Src/stm32g4xx_hal_cortex.c
    ${G4_HAL}/Src/stm32g4xx_hal_adc.c
    ${G4_HAL}/Src/stm32g4xx_hal_adc_ex.c
    ${G4_HAL}/Src/stm32g4xx_ll_adc.c
    ${G4_HAL}/Src/stm32g4xx_hal_fdcan.c
    ${G4_HAL}/Src/stm32g4xx_hal_spi.c
    ${G4_HAL}/Src/stm32g4xx_hal_spi_ex.c
    ${G4_HAL}/Src/stm32g4xx_hal_tim.c
    ${G4_HAL}/Src/stm32g4xx_hal_tim_ex.c
)

# Drivers Midllewares


set(USB_Device_Library_Src
    ${G4_ST_USB}/Core/Src/usbd_core.c
    ${G4_ST_USB}/Core/Src/usbd_ctlreq.c
    ${G4_ST_USB}/Core/Src/usbd_ioreq.c
    ${G4_ST_USB}/Class/CDC/Src/usbd_cdc.c
)

# Link directories setup
set(MX_LINK_DIRS

)
# Project static libraries
set(MX_LINK_LIBS
    STM32_Drivers
    USB_Device_Library

)
# Interface library for includes and symbols
add_library(stm32cubemx INTERFACE)
target_include_directories(stm32cubemx INTERFACE ${MX_Include_Dirs})
target_compile_definitions(stm32cubemx INTERFACE ${MX_Defines_Syms})

# Create STM32_Drivers static library
add_library(STM32_Drivers OBJECT)
target_sources(STM32_Drivers PRIVATE ${STM32_Drivers_Src})
target_link_libraries(STM32_Drivers PUBLIC stm32cubemx)


# Create USB_Device_Library static library
add_library(USB_Device_Library OBJECT)
target_sources(USB_Device_Library PRIVATE ${USB_Device_Library_Src})
target_link_libraries(USB_Device_Library PUBLIC stm32cubemx)

# Add STM32CubeMX generated application sources to the project
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MX_Application_Src})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE ${MX_LINK_DIRS})

# Add libraries to the project
target_link_libraries(${CMAKE_PROJECT_NAME} ${MX_LINK_LIBS})

# Add the map file to the list of files to be removed with 'clean' target
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES ADDITIONAL_CLEAN_FILES ${CMAKE_PROJECT_NAME}.map)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()
