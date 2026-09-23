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
    MODBUS_BUS_ERR_BUSY = -6,
};

/* 总线事务最多等待 1000 ms 获取共享 UART/RS485 事务锁。 */
#define MODBUS_BUS_LOCK_TIMEOUT_MS 1000U

/*
 * request_data 只包含功能码之后的数据，不包含从站地址、功能码和 CRC。
 * response_data 由总线层填充为完整响应帧，包含从站地址、功能码、数据和 CRC。
 * 原始事务只封装通用帧传输，不在总线层解释某个设备的业务含义。
 */
struct modbus_raw_request {
    uint8_t slave_id;              /* 目标从站地址。 */
    uint8_t function_code;         /* 标准或设备自定义功能码。 */
    const uint8_t *request_data;   /* 功能码之后的请求数据。 */
    uint16_t request_length;       /* request_data 的字节数。 */
    uint8_t *response_data;        /* 完整响应帧接收缓冲区。 */
    uint16_t response_capacity;    /* response_data 的容量。 */
    uint16_t expected_response_length; /* 正常响应的完整 ADU 长度。 */
    uint16_t response_length;      /* 实际响应帧长度，包含地址、功能码、数据和 CRC。 */
};

/* 一条物理总线的上下文、配置和互斥锁。 */
struct modbus_bus {
    modbus_t *ctx;                /* libmodbus 上下文，由本层创建和释放。 */
    SemaphoreHandle_t mutex;      /* 保护完整请求-响应事务的互斥锁。 */
    uint32_t baudrate;            /* 创建上下文时使用的波特率快照。 */
    char parity;                  /* 创建上下文时使用的校验方式快照。 */
    uint8_t data_bits;             /* 创建上下文时使用的数据位快照。 */
    uint8_t stop_bits;             /* 创建上下文时使用的停止位快照。 */
    bool initialized;              /* 总线对象和互斥锁是否均已初始化。 */
};

/*
 * bus 首次使用前必须为零初始化。活动对象重复 init 返回 BUSY，不能覆盖资源。
 * deinit 仅可在所有使用总线的任务停止、且没有在途事务时调用。
 */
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

/*
 * 发送 PMC006B6 同步定位所需的广播单寄存器写命令。
 * 目前仅允许广播地址 0、寄存器地址 0、功能码 0x06；不等待响应，
 * 返回成功只表示 RTU 请求已完整交给 UART 发送，不代表从站已执行。
 */
int modbus_bus_broadcast_write_register(struct modbus_bus *bus,
                                        uint16_t address, uint16_t value);

/* 自定义功能码和非标准 RTU 事务必须通过此接口，确保整笔事务持锁。 */
int modbus_bus_raw_transaction(struct modbus_bus *bus,
                               struct modbus_raw_request *request);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_BUS_H */
