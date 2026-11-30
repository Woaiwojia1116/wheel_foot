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
set(CMAKE_PROJECT_NAME wheel_foot)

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
    # ---- Module framework (dynamic init/add/remove) ----
    Framework/module_mgr.c
    # ---- User drivers (peripherals) ----
    User_driver/foc_utils.c
    User_driver/MagneticSensor.c
    User_driver/delay.c
    User_driver/filter.c
    User_driver/PID.c
    User_driver/mpu6050.c
    User_driver/sts3032.c
    User_driver/esp8266.c
    # ---- Board support / application ----
    BSP/IIC.c
    User_app/FOC.c
    User_app/myfreertos.c
    User_app/telemetry.c
    User_app/lqr_ctrl.c
    # ---- FreeRTOS kernel ----
    freertos/src/list.c
    freertos/src/queue.c
    freertos/src/tasks.c
    freertos/src/timers.c
    freertos/src/event_groups.c
    freertos/src/stream_buffer.c
    freertos/prot/heap_4.c
    freertos/prot-gcc/port.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Framework
    BSP
    User_app
    User_driver
    freertos/include
    freertos/prot-gcc
    freertos
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
