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

add_executable(test_host_protocol
    test_host_protocol.c
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c")
target_include_directories(test_host_protocol BEFORE PRIVATE
    "${REPO_ROOT}/Core/BSP/Host")
add_test(NAME host_protocol COMMAND test_host_protocol)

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
    "${REPO_ROOT}/Core/BSP/Host/host_protocol.c"
    "${REPO_ROOT}/Core/BSP/Host/host_transport.c"
    "${REPO_ROOT}/Core/BSP/Host/host_watchdog.c"
    "${REPO_ROOT}/Core/BSP/Host/host_status_reporter.c"
    "${REPO_ROOT}/Core/BSP/Motor/motor_base.c")
target_include_directories(test_host_service BEFORE PRIVATE
    "${HOST_STUBS}"
    "${REPO_ROOT}/Core/BSP/Host"
    "${REPO_ROOT}/Core/BSP/Motor")
add_test(NAME host_service COMMAND test_host_service)

add_executable(test_host_motor_worker
    test_host_motor_worker.c
    fake_freertos.c
    "${REPO_ROOT}/Core/BSP/Host/host_motor_worker.c"
    "${REPO_ROOT}/Core/BSP/Host/host_motor_job.c"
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
