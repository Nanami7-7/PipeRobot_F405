cmake_minimum_required(VERSION 3.16)
project(pipe_robot_host_tests C)

enable_testing()
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
set(HOST_STUBS "${CMAKE_CURRENT_LIST_DIR}/stubs")

add_executable(test_motor_lifecycle
    test_motor_lifecycle.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_motor_lifecycle BEFORE PRIVATE
    "${HOST_STUBS}"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME motor_lifecycle COMMAND test_motor_lifecycle)

add_executable(test_rs485_rx_ring
    test_rs485_rx_ring.c
    "${REPO_ROOT}/Core/BSP/RS485/rs485_rx_ring.c")
target_include_directories(test_rs485_rx_ring BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/RS485")
add_test(NAME rs485_rx_ring COMMAND test_rs485_rx_ring)

add_executable(test_board_rollback
    test_board_rollback.c
    board_test_doubles.c
    fake_freertos.c
    "${REPO_ROOT}/Core/Board/motors.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_board_rollback BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/Board"
    "${REPO_ROOT}/Core/BSP/Motor"
    "${REPO_ROOT}/Core/BSP/Modbus"
    "${REPO_ROOT}/Core/BSP/RS485")
add_test(NAME board_rollback COMMAND test_board_rollback)


add_executable(test_modbus_bus
    test_modbus_bus.c
    fake_modbus.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Modbus/modbus_bus.c")
target_include_directories(test_modbus_bus BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Modbus"
    "${REPO_ROOT}/Core/BSP/RS485")
add_test(NAME modbus_bus COMMAND test_modbus_bus)

add_executable(test_motor_stepper_profile
    test_motor_stepper_profile.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_stepper.c")
target_include_directories(test_motor_stepper_profile BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Motor"
    "${REPO_ROOT}/Core/BSP/Modbus"
    "${REPO_ROOT}/Core/Common")
add_test(NAME motor_stepper_profile COMMAND test_motor_stepper_profile)


add_executable(test_aux_io
    test_aux_io.c
    "${REPO_ROOT}/Core/BSP/AuxIO/aux_io.c")
target_include_directories(test_aux_io BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/AuxIO")
add_test(NAME aux_io COMMAND test_aux_io)

add_executable(test_diagnostics
    test_diagnostics.c
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_worker.c")
target_include_directories(test_diagnostics BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Diagnostics")
add_test(NAME diagnostics COMMAND test_diagnostics)

add_executable(test_diagnostics_prefault
    test_diagnostics_prefault.c
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_prefault.c")
target_include_directories(test_diagnostics_prefault BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Diagnostics")
add_test(NAME diagnostics_prefault COMMAND test_diagnostics_prefault)

add_executable(test_diagnostic_event_acceptance
    test_diagnostic_event_acceptance.c)
add_test(NAME diagnostic_event_acceptance COMMAND test_diagnostic_event_acceptance)

add_executable(test_board_services
    test_board_services.c
    test_board_services_stubs.c
    "${REPO_ROOT}/Core/Board/board_services.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c")
target_include_directories(test_board_services BEFORE PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/stubs_board_services"
    "${HOST_STUBS}"
    "${REPO_ROOT}/Core/Board"
    "${REPO_ROOT}/Core/BSP/AuxIO"
    "${REPO_ROOT}/Core/BSP/Diagnostics"
    "${REPO_ROOT}/Core/BSP/Storage"
    "${REPO_ROOT}/Core/BSP/Watchdog")
target_compile_options(test_board_services PRIVATE
    -ffunction-sections
    -fdata-sections)
target_link_options(test_board_services PRIVATE
    -Wl,--gc-sections)
add_test(NAME board_services COMMAND test_board_services)

add_executable(test_storage_fault_injection
    test_storage_fault_injection.c
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_worker.c")
target_include_directories(test_storage_fault_injection BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Diagnostics")
add_test(NAME storage_fault_injection COMMAND test_storage_fault_injection)

add_executable(test_host_protocol
    test_host_protocol.c
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c")
target_include_directories(test_host_protocol BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME host_protocol COMMAND test_host_protocol)

add_executable(test_host_aux_service
    test_host_aux_service.c
    "${REPO_ROOT}/Core/BSP/Host/host_aux_service.c"
    "${REPO_ROOT}/Core/BSP/AuxIO/aux_io.c"
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c")
target_include_directories(test_host_aux_service BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/AuxIO")
add_test(NAME host_aux_service COMMAND test_host_aux_service)

add_executable(test_host_diagnostic_service
    test_host_diagnostic_service.c
    "${REPO_ROOT}/Core/BSP/Host/host_diagnostic_service.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c")
target_include_directories(test_host_diagnostic_service BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/Diagnostics")
add_test(NAME host_diagnostic_service COMMAND test_host_diagnostic_service)

add_executable(test_motor_era
    test_motor_era.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_era.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_era_protocol.c")
target_include_directories(test_motor_era BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Motor"
    "${REPO_ROOT}/Core/BSP/Modbus"
    "${REPO_ROOT}/Core/Common")
add_test(NAME motor_era COMMAND test_motor_era)
add_executable(test_host_watchdog
    test_host_watchdog.c
    "${REPO_ROOT}/Core/BSP/Host/host_watchdog.c")
target_include_directories(test_host_watchdog BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME host_watchdog COMMAND test_host_watchdog)
add_executable(test_health_watchdog
    test_health_watchdog.c
    "${REPO_ROOT}/Core/BSP/Watchdog/host_health_watchdog.c")
target_include_directories(test_health_watchdog BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Watchdog")
add_test(NAME health_watchdog COMMAND test_health_watchdog)
add_executable(test_host_iwdg_runtime
    test_host_iwdg_runtime.c
    "${REPO_ROOT}/Core/BSP/Watchdog/host_iwdg_runtime.c"
    "${REPO_ROOT}/Core/BSP/Watchdog/host_health_watchdog.c")
target_include_directories(test_host_iwdg_runtime BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Watchdog")
add_test(NAME host_iwdg_runtime COMMAND test_host_iwdg_runtime)

add_executable(test_diagnostics_w25q64_storage
    test_diagnostics_w25q64_storage.c
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_worker.c"
    "${REPO_ROOT}/Core/BSP/Storage/w25q64_nor.c"
    "${REPO_ROOT}/Core/BSP/Storage/diagnostics_w25q64_storage.c")
target_include_directories(test_diagnostics_w25q64_storage BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Diagnostics"
    "${REPO_ROOT}/Core/BSP/Storage")
add_test(NAME diagnostics_w25q64_storage COMMAND test_diagnostics_w25q64_storage)
add_executable(test_w25q64_nor
    test_w25q64_nor.c
    "${REPO_ROOT}/Core/BSP/Storage/w25q64_nor.c")
target_include_directories(test_w25q64_nor BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Storage")
add_test(NAME w25q64_nor COMMAND test_w25q64_nor)

# Exercise the STM32 HAL adapter with an isolated HAL test double.  This covers
# SPI2 mode validation and the adapter's whole-callback timeout budget without
# requiring target hardware or pulling the production HAL into host tests.
add_executable(test_w25q64_spi2_adapter
    test_w25q64_spi2_adapter.c
    "${REPO_ROOT}/Core/BSP/Storage/w25q64_spi2_adapter.c"
    "${REPO_ROOT}/Core/BSP/Storage/w25q64_nor.c")
target_include_directories(test_w25q64_spi2_adapter BEFORE PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/stubs_w25q64"
    "${REPO_ROOT}/Core/BSP/Storage")
add_test(NAME w25q64_spi2_adapter COMMAND test_w25q64_spi2_adapter)

add_executable(test_host_transport
    test_host_transport.c
    "${REPO_ROOT}/Core/BSP/Host/host_transport.c"
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c")
target_include_directories(test_host_transport BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME host_transport COMMAND test_host_transport)
add_executable(test_host_status_reporter
    test_host_status_reporter.c
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c"
    "${REPO_ROOT}/Core/BSP/Host/host_status_reporter.c")
target_include_directories(test_host_status_reporter BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME host_status_reporter COMMAND test_host_status_reporter)
add_executable(test_host_dispatch
    test_host_dispatch.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_dispatch.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c"
    "${REPO_ROOT}/Core/BSP/Host/host_watchdog.c"
    "${REPO_ROOT}/Core/BSP/Host/host_status_reporter.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_dispatch BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_dispatch COMMAND test_host_dispatch)
add_executable(test_host_service
    test_host_service.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_service.c"
    "${REPO_ROOT}/Core/BSP/Host/host_dispatch.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_port.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_executor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c"
    "${REPO_ROOT}/Core/BSP/Host/host_transport.c"
    "${REPO_ROOT}/Core/BSP/Host/host_watchdog.c"
    "${REPO_ROOT}/Core/BSP/Host/host_status_reporter.c"
    "${REPO_ROOT}/Core/BSP/Host/host_aux_service.c"
    "${REPO_ROOT}/Core/BSP/Host/host_diagnostic_service.c"
    "${REPO_ROOT}/Core/BSP/AuxIO/aux_io.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_prefault.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_worker.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_service BEFORE PRIVATE
    "${HOST_STUBS}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/AuxIO"
    "${REPO_ROOT}/Core/BSP/Diagnostics"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_service COMMAND test_host_service)

add_executable(test_host_motor_worker
    test_host_motor_worker.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_motor_worker BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_motor_worker COMMAND test_host_motor_worker)

add_executable(test_host_motor_executor
    test_host_motor_executor.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_motor_executor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_motor_executor BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_motor_executor COMMAND test_host_motor_executor)

add_executable(test_host_motor_port
    test_host_motor_port.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_motor_port.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_executor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_motor_port BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_motor_port COMMAND test_host_motor_port)

# The RTOS queue adapter is introduced in the worker stage.  Keep its tests
# isolated until the production API is present so the existing host test suite
# remains buildable on the transition commit.
set(HOST_MOTOR_ASYNC_PORT_SOURCE
    "${REPO_ROOT}/Core/BSP/Host/host_motor_async_port.c")
set(HOST_MOTOR_ASYNC_PORT_HEADER
    "${REPO_ROOT}/Core/BSP/Host/host_motor_async_port.h")
if(EXISTS "${HOST_MOTOR_ASYNC_PORT_SOURCE}" AND
   EXISTS "${HOST_MOTOR_ASYNC_PORT_HEADER}")
    set(HOST_MOTOR_ASYNC_QUEUE_STUB_DIR
        "${CMAKE_CURRENT_BINARY_DIR}/host_motor_async_queue_stub")
    file(MAKE_DIRECTORY "${HOST_MOTOR_ASYNC_QUEUE_STUB_DIR}")
    file(WRITE "${HOST_MOTOR_ASYNC_QUEUE_STUB_DIR}/queue.h" [=[
#ifndef TEST_QUEUE_H
#define TEST_QUEUE_H

#include "FreeRTOS.h"

typedef unsigned UBaseType_t;
typedef struct test_queue *QueueHandle_t;

#ifndef pdPASS
#define pdPASS pdTRUE
#endif

QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t item_size);
BaseType_t xQueueSend(QueueHandle_t queue,
                      const void *item,
                      TickType_t ticks_to_wait);
BaseType_t xQueueReceive(QueueHandle_t queue,
                         void *item,
                         TickType_t ticks_to_wait);
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t queue);
void vQueueDelete(QueueHandle_t queue);

#endif /* TEST_QUEUE_H */
]=])

    add_executable(test_host_motor_async_port
        test_host_motor_async_port.c
        fake_freertos.c
        "${HOST_MOTOR_ASYNC_PORT_SOURCE}"
        "${REPO_ROOT}/Core/BSP/Host/host_motor_port.c"
        "${REPO_ROOT}/Core/BSP/Host/host_motor_executor.c"
        "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
        "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
        "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
    target_include_directories(test_host_motor_async_port BEFORE PRIVATE
        "${HOST_MOTOR_ASYNC_QUEUE_STUB_DIR}"
        "${HOST_STUBS}"
        "${CMAKE_CURRENT_LIST_DIR}"
        "${REPO_ROOT}/Core/BSP/Host"
        "${REPO_ROOT}/Core/BSP/Motor")
    add_test(NAME host_motor_async_port COMMAND test_host_motor_async_port)
else()
    message(STATUS
        "Skipping host_motor_async_port: planned async port API is not present")
endif()
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME host_protocol_docs
        COMMAND ${Python3_EXECUTABLE}
                "${REPO_ROOT}/Docs/tools/verify_host_aux_diagnostic_protocol.py")
else()
    message(STATUS "Skipping host_protocol_docs: Python3 interpreter not found")
endif()

if(Python3_Interpreter_FOUND)
    add_test(NAME host_protocol_golden_frames
        COMMAND ${Python3_EXECUTABLE}
                "${REPO_ROOT}/Docs/tools/verify_host_protocol_golden_frames.py")
endif()



add_executable(test_host_runtime
    test_host_runtime.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_runtime.c"
    "${REPO_ROOT}/Core/BSP/Host/host_transport_stm32.c"
    "${REPO_ROOT}/Core/BSP/Host/host_service.c"
    "${REPO_ROOT}/Core/BSP/Host/host_dispatch.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_port.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_executor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_async_port.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c"
    "${REPO_ROOT}/Core/BSP/Host/host_transport.c"
    "${REPO_ROOT}/Core/BSP/Host/host_watchdog.c"
    "${REPO_ROOT}/Core/BSP/Host/host_status_reporter.c"
    "${REPO_ROOT}/Core/BSP/Host/host_aux_service.c"
    "${REPO_ROOT}/Core/BSP/Host/host_diagnostic_service.c"
    "${REPO_ROOT}/Core/BSP/AuxIO/aux_io.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_prefault.c"
    "${REPO_ROOT}/Core/BSP/Diagnostics/diagnostics_worker.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_runtime BEFORE PRIVATE
    "${HOST_STUBS}"
    "${CMAKE_CURRENT_LIST_DIR}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/RS485"
    "${REPO_ROOT}/Core/BSP/AuxIO"
    "${REPO_ROOT}/Core/BSP/Diagnostics"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_runtime COMMAND test_host_runtime)

add_executable(test_dc_motor test_dc_motor.c "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c")
target_include_directories(test_dc_motor BEFORE PRIVATE "${HOST_STUBS}" "${REPO_ROOT}/Core/BSP/Motor" "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME dc_motor COMMAND test_dc_motor)

add_executable(test_vehicle_drive
    test_vehicle_drive.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_vehicle_drive BEFORE PRIVATE
    "${HOST_STUBS}"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME vehicle_drive COMMAND test_vehicle_drive)
# Diagnostic DC snapshot declarations share the motor public type only.
foreach(diag_target test_diagnostics test_storage_fault_injection test_host_diagnostic_service test_diagnostics_w25q64_storage)
    target_include_directories(${diag_target} BEFORE PRIVATE "${HOST_STUBS}" "${REPO_ROOT}/Core/BSP/Motor")
endforeach()

add_executable(test_board_pwm_controls
    test_board_pwm_controls.c
    "${REPO_ROOT}/Core/BSP/Motor/dc_motor.c"
    "${REPO_ROOT}/Core/BSP/Motor/vehicle_drive.c")
target_include_directories(test_board_pwm_controls BEFORE PRIVATE
    "${HOST_STUBS}"
    "${REPO_ROOT}/Core/BSP/Motor"
    "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME board_pwm_controls COMMAND test_board_pwm_controls)
