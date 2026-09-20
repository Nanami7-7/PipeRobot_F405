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

enum modbus_bus_result {
    MODBUS_BUS_OK = 0,
    MODBUS_BUS_ERR_INVALID = -1,
    MODBUS_BUS_ERR_IO = -2,
    MODBUS_BUS_ERR_TIMEOUT = -3,
    MODBUS_BUS_ERR_PROTOCOL = -4,
    MODBUS_BUS_ERR_DEVICE = -5,
};

/* request_data 不包含从站地址和功能码，response_data 包含完整响应帧。 */
struct modbus_raw_request {
    uint8_t slave_id;
    uint8_t function_code;
    const uint8_t *request_data;
    uint16_t request_length;
    uint8_t *response_data;
    uint16_t response_capacity;
    uint16_t response_length;
};

struct modbus_bus {
    modbus_t *ctx;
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
