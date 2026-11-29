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
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_aux_service.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_diagnostic_service.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_status_reporter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_job.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor/dc_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor/vehicle_drive.c
    Core/Board/board_pwm_controls.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_executor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_worker.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_motor_async_port.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_dispatch.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host/host_service.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Watchdog/host_health_watchdog.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Watchdog/host_iwdg_runtime.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/AuxIO/aux_io.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Diagnostics/diagnostics.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Diagnostics/diagnostics_prefault.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Diagnostics/diagnostics_worker.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Storage/w25q64_nor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Storage/w25q64_spi2_adapter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Storage/diagnostics_w25q64_storage.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Watchdog/stm32_iwdg_adapter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Watchdog/stm32_reset_capture.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Board/motors.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Board/board_services.c
    # demo_axis_sequence.c 只在演示构建里编入，见下方 DEMO_AXIS_SEQUENCE。
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/RS485
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Modbus
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Motor
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Host
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Watchdog
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/AuxIO
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Diagnostics
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/BSP/Storage
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Common
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Board
)

# Bench bring-up: execute motion commands without the external-flash journal.
# Keep OFF for production; enable only while the W25Q64 is being repaired.
option(BENCH_SKIP_MOTION_JOURNAL
       "Execute motion without the external-flash journal" OFF)

# ---------------------------------------------------------------------------
# 两套构建：演示模式 / 实际使用模式
#
#   Demo（演示模式）
#     cmake --preset Demo      -> Debug + DEMO_AXIS_SEQUENCE=ON + 跳过存储 journal
#     上电等三轴就绪后自动跑演示序列（轴3 +30/-30 -> 轴2 ±360 -> 轴1 往返）；
#     上位机发运动类命令时立即让路并退出整轮演示。
#     跳过 journal 是因为台架板 W25Q64 slot5 坏单元会让运动命令被 0x0013 拦下，
#     演示只需要"能动"，不需要掉电可恢复的运动日志。
#
#   Product（实际使用模式）
#     cmake --preset Product   -> Release + DEMO_AXIS_SEQUENCE=OFF
#     上电静默，只执行上位机命令；演示代码根本不参与编译（省 flash、无自走风险）。
#
# 注意：默认值必须是 OFF。任何忘了显式打开演示的构建，都应该表现为"上电不动"。
# ---------------------------------------------------------------------------
option(DEMO_AXIS_SEQUENCE "Run the power-on axis demo sequence" OFF)

# 演示期间抓取驱动器寄存器快照（每轮多占约 0.7 s 总线时间）。
# 只在现场排查时打开，正式演示保持 OFF。
option(DEMO_CAPTURE_REGS "Capture drive register snapshots during the demo" OFF)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<BOOL:${BENCH_SKIP_MOTION_JOURNAL}>:HOST_SERVICE_MOTION_JOURNAL_ENABLED=0>
    $<$<BOOL:${DEMO_AXIS_SEQUENCE}>:DEMO_AXIS_SEQUENCE=1>
    $<$<NOT:$<BOOL:${DEMO_AXIS_SEQUENCE}>>:DEMO_AXIS_SEQUENCE=0>
    $<$<BOOL:${DEMO_CAPTURE_REGS}>:DEMO_CAPTURE_REGS=1>
    $<$<NOT:$<BOOL:${DEMO_CAPTURE_REGS}>>:DEMO_CAPTURE_REGS=0>
)

# 演示序列源文件只在演示构建里加入：Product 构建连目标文件都不生成，
# 既省 flash，也从根上不存在"误触发上电自走"的可能。
if(DEMO_AXIS_SEQUENCE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Board/demo_axis_sequence.c)
    message(STATUS "DEMO_AXIS_SEQUENCE=ON  -> 演示模式：上电自动执行动作序列")
else()
    message(STATUS "DEMO_AXIS_SEQUENCE=OFF -> 实际使用模式：上电静默，只执行上位机命令")
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    libmodbus
    # Add user defined libraries
)

# Export standard programming images next to the ELF for ST-LINK/J-Link,
# STM32CubeProgrammer, and production flashing tools.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.bin and ${CMAKE_PROJECT_NAME}.hex"
)

