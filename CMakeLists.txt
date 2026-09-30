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
set(CMAKE_PROJECT_NAME PipeRobot_F405RGT6)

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
add_subdirectory(cmake/libmodbus)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Board support and protocol adapter sources
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/RS485/bsp_rs485.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/RS485/rs485_rx_ring.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Modbus/uart_device.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Modbus/uart_device_rs485.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Modbus/modbus_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor/motor_base.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor/motor_stepper.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor/motor_era.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor/motor_era_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_transport.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_transport_stm32.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_runtime.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_watchdog.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_status_reporter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_job.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_executor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_worker.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_async_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_dispatch.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_service.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Board/motors.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/RS485
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Modbus
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Common
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Board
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
    libmodbus
    # Add user defined libraries
)


