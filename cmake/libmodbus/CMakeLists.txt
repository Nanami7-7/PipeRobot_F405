cmake_minimum_required(VERSION 3.22)

# STM32/FreeRTOS-oriented libmodbus integration.
# The POSIX TCP and POSIX RTU backends are intentionally not compiled for
# this bare-metal STM32 target. modbus-st-rtu.c uses the UART_Device adapter.

set(LIBMODBUS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/libmodbus)

add_library(libmodbus STATIC
    ${LIBMODBUS_DIR}/modbus.c
    ${LIBMODBUS_DIR}/modbus-data.c
    ${LIBMODBUS_DIR}/modbus-st-rtu.c
    ${LIBMODBUS_DIR}/errno.c
)

target_include_directories(libmodbus
    PUBLIC
        ${LIBMODBUS_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/BSP/Modbus
)

# Inherit STM32 HAL, CMSIS and FreeRTOS include paths/definitions.
target_link_libraries(libmodbus
    PUBLIC
        stm32cubemx
)

# Keep the library's STM32 port explicit for application code and tooling.
target_compile_definitions(libmodbus
    PUBLIC
        LIBMODBUS_STM32=1
)
