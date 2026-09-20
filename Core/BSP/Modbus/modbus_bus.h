/**
 * @file    modbus_bus.h
 * @brief   共享 Modbus RTU 总线抽象。
 *
 * 一个总线对象对应一条物理 UART/RS485 链路。标准寄存器访问和自定义功能码
 * 事务都必须经过本层，从而保证从站选择、事务完整性和总线互斥锁规则一致。
 */
#ifndef MODBUS_BUS_H
#define MODBUS_BUS_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "modbus.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 总线层错误码；上层驱动会将其转换为 motor_result。 */
enum modbus_bus_result {
    MODBUS_BUS_OK = 0,
    MODBUS_BUS_ERR_INVALID = -1,
    MODBUS_BUS_ERR_IO = -2,
    MODBUS_BUS_ERR_TIMEOUT = -3,
    MODBUS_BUS_ERR_PROTOCOL = -4,
    MODBUS_BUS_ERR_DEVICE = -5,
};

/* request_data 不包含从站地址和功能码，response_data 包含完整响应帧。 */
/* 原始事务只封装通用帧传输，不在总线层解释某个设备的业务含义。 */
struct modbus_raw_request {
    /* 目标从站地址。 */
    uint8_t slave_id;
    /* 标准或设备自定义功能码。 */
    uint8_t function_code;
    const uint8_t *request_data;
    uint16_t request_length;
    uint8_t *response_data;
    uint16_t response_capacity;
    uint16_t response_length;
};

/* 一条物理总线的上下文、配置和互斥锁。 */
struct modbus_bus {
    /* libmodbus 上下文，由本层创建和释放。 */
    modbus_t *ctx;
    /* 保护完整 Modbus 请求响应事务的 FreeRTOS 互斥锁。 */
    SemaphoreHandle_t mutex;
    uint32_t baudrate;
    char parity;
    uint8_t data_bits;
    uint8_t stop_bits;
    bool initialized;
};

int modbus_bus_init(struct modbus_bus *bus, const char *device, int baudrate,
                    char parity, int data_bits, int stop_bits);
int modbus_bus_deinit(struct modbus_bus *bus);
bool modbus_bus_is_initialized(const struct modbus_bus *bus);

int modbus_bus_read_holding(struct modbus_bus *bus, uint8_t slave_id,
                            uint16_t address, uint16_t *data, uint16_t count);
int modbus_bus_write_register(struct modbus_bus *bus, uint8_t slave_id,
                              uint16_t address, uint16_t value);
int modbus_bus_write_registers(struct modbus_bus *bus, uint8_t slave_id,
                               uint16_t address, const uint16_t *data,
                               uint16_t count);

/* 自定义功能码和非标准 RTU 事务必须通过此接口，确保整笔事务持锁。 */
int modbus_bus_raw_transaction(struct modbus_bus *bus,
                               struct modbus_raw_request *request);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_BUS_H */
