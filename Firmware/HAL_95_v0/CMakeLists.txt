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
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME HAL_95)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # BSP drivers
    bsp/bsp.c
    bsp/bsp_drv8833.c
    bsp/bsp_encoder.c
    bsp/bsp_neopixel.c
    bsp/bsp_charger.c
    bsp/bsp_fuel_gauge.c
    bsp/bsp_tof.c
    bsp/VL53L0X.c
    bsp/bsp_apds9960_color.c
    bsp/bsp_esp32_bt.c
    bsp/bsp_servo.c
    bsp/bsp_buzzer.c
    bsp/bsp_oled.c
    bsp/sbc_oled/ssd1306.c
    bsp/sbc_oled/ssd1306_fonts.c

    # Application
    app/app.c
    app/app_auton.c
    app/app_bt.c
    app/app_fsm.c
    app/app_interface.c
    app/app_odometry.c
    app/app_pid.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    bsp
    bsp/sbc_oled
    app
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    HAL_95_FREERTOS_BUILD=1
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
