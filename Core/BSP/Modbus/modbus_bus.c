/**
 * @file    modbus_bus.c
 * @brief   共享 Modbus RTU 总线实现。
 *
 * 每笔事务都在同一个互斥锁保护下完成“选择从站—发送—接收—校验”，
 * 防止多个任务或多个电机对象交叉使用同一条 RS485 总线。
 */
#include "modbus_bus.h"

#include <stddef.h>
#include <string.h>

#include "errno.h"

#include "bsp_rs485_conf.h"

/* 将 libmodbus/底层 UART 的 errno 统一映射为总线层错误码。 */
static int modbus_bus_map_error(void)
{
    return errno == ETIMEDOUT ? MODBUS_BUS_ERR_TIMEOUT : MODBUS_BUS_ERR_IO;
}

/* 锁的粒度覆盖完整事务，不能只锁发送或只锁接收。 */
static int modbus_bus_lock(struct modbus_bus *bus)
{
    if (bus == NULL || bus->ctx == NULL || bus->mutex == NULL ||
        !bus->initialized) {
        return MODBUS_BUS_ERR_INVALID;
    }

    return xSemaphoreTake(bus->mutex, portMAX_DELAY) == pdTRUE
               ? MODBUS_BUS_OK
               : MODBUS_BUS_ERR_IO;
}

static void modbus_bus_unlock(struct modbus_bus *bus)
{
    (void)xSemaphoreGive(bus->mutex);
}

static int modbus_bus_select_slave(struct modbus_bus *bus, uint8_t slave_id)
{
    if (modbus_set_slave(bus->ctx, (int)slave_id) < 0) {
        return modbus_bus_map_error();
    }
    return MODBUS_BUS_OK;
}

/* 创建 libmodbus 上下文、设置超时、创建锁并建立连接；失败时逐级回收资源。 */
int modbus_bus_init(struct modbus_bus *bus,
                    const char *device,
                    int baudrate,
                    char parity,
                    int data_bits,
                    int stop_bits)
{
    if (bus == NULL || device == NULL || baudrate <= 0 ||
        data_bits <= 0 || stop_bits <= 0) {
        return MODBUS_BUS_ERR_INVALID;
    }

    (void)memset(bus, 0, sizeof(*bus));
    bus->baudrate = (uint32_t)baudrate;
    bus->parity = parity;
    bus->data_bits = (uint8_t)data_bits;
    bus->stop_bits = (uint8_t)stop_bits;

    bus->ctx = modbus_new_st_rtu(device, baudrate, parity, data_bits, stop_bits);
    if (bus->ctx == NULL) {
        return modbus_bus_map_error();
    }

    /*
     * libmodbus 的超时必须在连接前设置。响应超时控制整笔 RTU 请求，
     * 字节超时控制已经收到首字节后，帧内相邻字节之间允许的最大间隔。
     * 这些值以微秒传给 libmodbus，底层 UART 适配层再转换为毫秒。
     */
    if (modbus_set_response_timeout(
            bus->ctx, 0U, BSP_RS485_MODBUS_RESPONSE_TIMEOUT_MS * 1000U) < 0 ||
        modbus_set_byte_timeout(
            bus->ctx, 0U, BSP_RS485_MODBUS_BYTE_TIMEOUT_MS * 1000U) < 0) {
        modbus_free(bus->ctx);
        bus->ctx = NULL;
        return modbus_bus_map_error();
    }

    bus->mutex = xSemaphoreCreateMutex();
    if (bus->mutex == NULL) {
        modbus_free(bus->ctx);
        bus->ctx = NULL;
        return MODBUS_BUS_ERR_IO;
    }

    if (modbus_connect(bus->ctx) < 0) {
        vSemaphoreDelete(bus->mutex);
        modbus_free(bus->ctx);
        bus->mutex = NULL;
        bus->ctx = NULL;
        return modbus_bus_map_error();
    }

    bus->initialized = true;
    return MODBUS_BUS_OK;
}

/* 释放连接、libmodbus 上下文和互斥锁，并清空总线状态。 */
int modbus_bus_deinit(struct modbus_bus *bus)
{
    if (bus == NULL) {
        return MODBUS_BUS_ERR_INVALID;
    }

    if (bus->ctx != NULL) {
        modbus_close(bus->ctx);
        modbus_free(bus->ctx);
    }
    if (bus->mutex != NULL) {
        vSemaphoreDelete(bus->mutex);
    }

    (void)memset(bus, 0, sizeof(*bus));
    return MODBUS_BUS_OK;
}

bool modbus_bus_is_initialized(const struct modbus_bus *bus)
{
    return bus != NULL && bus->initialized && bus->ctx != NULL &&
           bus->mutex != NULL;
}

/* 标准保持寄存器读取：选择从站和读取操作在同一把锁内完成。 */
int modbus_bus_read_holding(struct modbus_bus *bus,
                            uint8_t slave_id,
                            uint16_t address,
                            uint16_t *data,
                            uint16_t count)
{
    if (data == NULL || count == 0U || count > 125U) {
        return MODBUS_BUS_ERR_INVALID;
    }

    int ret = modbus_bus_lock(bus);
    if (ret != MODBUS_BUS_OK) {
        return ret;
    }

    ret = modbus_bus_select_slave(bus, slave_id);
    if (ret == MODBUS_BUS_OK &&
        modbus_read_registers(bus->ctx, (int)address, (int)count, data) < 0) {
        ret = modbus_bus_map_error();
    }

    modbus_bus_unlock(bus);
    return ret;
}

/* 标准 0x06 单寄存器写入。 */
int modbus_bus_write_register(struct modbus_bus *bus,
                              uint8_t slave_id,
                              uint16_t address,
                              uint16_t value)
{
    int ret = modbus_bus_lock(bus);
    if (ret != MODBUS_BUS_OK) {
        return ret;
    }

    ret = modbus_bus_select_slave(bus, slave_id);
    if (ret == MODBUS_BUS_OK &&
        modbus_write_register(bus->ctx, (int)address, value) < 0) {
        ret = modbus_bus_map_error();
    }

    modbus_bus_unlock(bus);
    return ret;
}

/* 标准 0x06 单寄存器写入。 */
/* 标准 0x10 多寄存器写入。 */
int modbus_bus_write_registers(struct modbus_bus *bus,
                               uint8_t slave_id,
                               uint16_t address,
                               const uint16_t *data,
                               uint16_t count)
{
    if (data == NULL || count == 0U || count > 123U) {
        return MODBUS_BUS_ERR_INVALID;
    }

    int ret = modbus_bus_lock(bus);
    if (ret != MODBUS_BUS_OK) {
        return ret;
    }

    ret = modbus_bus_select_slave(bus, slave_id);
    if (ret == MODBUS_BUS_OK &&
        modbus_write_registers(bus->ctx, (int)address, (int)count, data) < 0) {
        ret = modbus_bus_map_error();
    }

    modbus_bus_unlock(bus);
    return ret;
}

/* 自定义功能码也必须经过统一的地址、功能码、异常响应和长度校验。 */
int modbus_bus_raw_transaction(struct modbus_bus *bus,
                               struct modbus_raw_request *request)
{
    uint8_t frame[MODBUS_MAX_ADU_LENGTH];
    uint8_t response[MODBUS_MAX_ADU_LENGTH];
    int ret;

    if (request == NULL || request->response_data == NULL ||
        request->response_capacity == 0U || request->request_length >
        (MODBUS_MAX_PDU_LENGTH - 1U)) return MODBUS_BUS_ERR_INVALID;
    if (request->request_length > 0U && request->request_data == NULL)
        return MODBUS_BUS_ERR_INVALID;

    ret = modbus_bus_lock(bus);
    if (ret != MODBUS_BUS_OK) return ret;
    request->response_length = 0U;
    ret = modbus_bus_select_slave(bus, request->slave_id);
    if (ret == MODBUS_BUS_OK) {
        frame[0] = request->slave_id;
        frame[1] = request->function_code;
        if (request->request_length > 0U)
            (void)memcpy(&frame[2], request->request_data, request->request_length);
        if (modbus_send_raw_request(bus->ctx, frame,
                                     (int)(request->request_length + 2U)) < 0) {
            ret = modbus_bus_map_error();
        } else {
            int response_length = modbus_receive_confirmation(bus->ctx, response);
            if (response_length < 0) {
                ret = modbus_bus_map_error();
            } else if (response_length < 2 || response[0] != request->slave_id) {
                ret = MODBUS_BUS_ERR_PROTOCOL;
            } else if ((response[1] & 0x80U) != 0U) {
                ret = MODBUS_BUS_ERR_DEVICE;
            } else if (response[1] != request->function_code) {
                ret = MODBUS_BUS_ERR_PROTOCOL;
            } else if ((uint16_t)response_length > request->response_capacity) {
                ret = MODBUS_BUS_ERR_INVALID;
            } else {
                (void)memcpy(request->response_data, response, (size_t)response_length);
                request->response_length = (uint16_t)response_length;
            }
        }
    }
    modbus_bus_unlock(bus);
    return ret;
}
