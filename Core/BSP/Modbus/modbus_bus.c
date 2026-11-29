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
#include "task.h"

#include "bsp_rs485_conf.h"

/* 将 libmodbus/底层 UART 的 errno 统一映射为总线层错误码。 */
/* ---- 临时调试捕获：定位 ERA 0x78/0x01 响应格式问题，用 SWD 读 ---- */
volatile int32_t g_bus_dbg_errno;        /* 最近一次 map_error 的 errno */
volatile int32_t g_bus_dbg_ret;          /* 最近一次事务返回码 */
volatile uint16_t g_bus_dbg_func;        /* 最近一次事务功能码 */
volatile uint16_t g_bus_dbg_reg;         /* 最近一次事务寄存器地址 */
volatile uint8_t g_bus_dbg_resp[8];      /* raw 事务失败时已读到的响应字节 */
volatile int32_t g_bus_dbg_resp_avail;   /* 1 表示 g_bus_dbg_resp 有效 */

static int modbus_bus_map_error(void)
{
    int ret;

    /*
     * libmodbus 使用独立的错误码空间表示 Modbus 异常和协议错误。
     * 这里统一转换为总线层错误，避免驱动层依赖 libmodbus 的 errno。
     */
    g_bus_dbg_errno = errno; /* 调试捕获 */
    if (errno == EINVAL) {
        ret = MODBUS_BUS_ERR_INVALID;
    } else if (errno == ETIMEDOUT) {
        ret = MODBUS_BUS_ERR_TIMEOUT;
    } else if (errno == EMBBADCRC || errno == EMBBADDATA || errno == EMBBADEXC ||
               errno == EMBUNKEXC || errno == EMBBADSLAVE) {
        ret = MODBUS_BUS_ERR_PROTOCOL;
    } else if (errno >= EMBXILFUN &&
               errno < (EMBXILFUN + MODBUS_EXCEPTION_MAX - 1)) {
        ret = MODBUS_BUS_ERR_DEVICE;
    } else {
        ret = MODBUS_BUS_ERR_IO;
    }
    g_bus_dbg_ret = ret; /* 调试捕获 */
    return ret;
}
/*
 * 标准请求失败后清理 UART 接收残留，保证下一笔事务从干净的帧边界开始。
 * flush 只是恢复接收状态，不能覆盖本次事务的 errno 或总线错误映射。
 */
static int modbus_bus_map_error_after_flush(modbus_t *ctx)
{
    int saved_errno = errno;
    int ret = modbus_bus_map_error();

    (void)modbus_flush(ctx);
    errno = saved_errno;
    return ret;
}

/* RTU 从站地址 0 是广播地址，但广播请求没有响应，不能用于本接口。 */
static bool modbus_bus_valid_slave(uint8_t slave_id)
{
    return slave_id >= 1U && slave_id <= 247U;
}

/* 原始事务要求普通功能码，异常功能码由总线层根据响应判断。 */
static bool modbus_bus_valid_function(uint8_t function_code)
{
    return function_code >= 1U && function_code < 0x80U;
}

/* 锁的粒度覆盖完整事务，不能只锁发送或只锁接收。 */
static int modbus_bus_lock(struct modbus_bus *bus)
{
    TickType_t wait_ticks = 0U;

    if (bus == NULL || bus->ctx == NULL || bus->mutex == NULL ||
        !bus->initialized) {
        return MODBUS_BUS_ERR_INVALID;
    }

    /* 调度器运行后最多等待 1000 ms；调度器启动前只尝试立即获取。 */
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        wait_ticks = pdMS_TO_TICKS(MODBUS_BUS_LOCK_TIMEOUT_MS);
        if (wait_ticks == 0U) {
            wait_ticks = 1U;
        }
    }

    return xSemaphoreTake(bus->mutex, wait_ticks) == pdTRUE
               ? MODBUS_BUS_OK
               : MODBUS_BUS_ERR_TIMEOUT;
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
    /* 只允许构造空对象，禁止 memset 覆盖仍活动的上下文或互斥锁。 */
    if (bus->ctx != NULL || bus->mutex != NULL || bus->initialized) {
        return MODBUS_BUS_ERR_BUSY;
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
     * libmodbus 的超时必须在连接前设置。响应超时用于等待首字节，
     * 字节超时用于收到首字节后判断帧内相邻字节的最大间隔。
     * 19200、8N1 时一个字符约 0.52 ms，3.5 个字符间隔约 1.82 ms；
     * 当前 5 ms 字节超时为总线抖动预留了余量，但不会把异常长帧
     * 无限期地当作同一帧接收。配置宏的单位是毫秒，libmodbus
     * set_*_timeout() 的第二个时间参数是微秒，因此这里乘以 1000。
     * UART 适配层接收到的 timeout 又是毫秒，不能在此处传 FreeRTOS tick。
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

/*
 * 释放连接、libmodbus 上下文和互斥锁，并清空总线状态。
 * 调用者必须先停止所有总线访问任务并确保没有在途事务。
 */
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
        ret = modbus_bus_map_error_after_flush(bus->ctx);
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
        ret = modbus_bus_map_error_after_flush(bus->ctx);
        g_bus_dbg_func = 0x06U;     /* 调试捕获 */
        g_bus_dbg_reg = address;    /* 调试捕获 */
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
        ret = modbus_bus_map_error_after_flush(bus->ctx);
    }

    modbus_bus_unlock(bus);
    return ret;
}

/*
 * PMC006B6 同步定位仅使用地址 0、功能码 0x06、寄存器 0。
 * 广播没有响应帧，故不能调用会等待确认的 modbus_write_register()。
 */
int modbus_bus_broadcast_write_register(struct modbus_bus *bus,
                                        uint16_t address, uint16_t value)
{
    uint8_t request[6];
    int ret;

    /* 避免把这个受限接口误用为任意寄存器广播写接口。 */
    if (address != 0U) {
        return MODBUS_BUS_ERR_INVALID;
    }

    ret = modbus_bus_lock(bus);
    if (ret != MODBUS_BUS_OK) {
        return ret;
    }

    request[0] = 0U;       /* Modbus 广播从站地址 */
    request[1] = 0x06U;    /* 写单个保持寄存器 */
    request[2] = 0U;       /* 同步控制寄存器地址高字节 */
    request[3] = 0U;       /* 同步控制寄存器地址低字节 */
    request[4] = (uint8_t)(value >> 8);
    request[5] = (uint8_t)(value & 0x00FFU);

    /* raw API 负责补 RTU CRC；此处只发送，不进入响应解析。 */
    ret = modbus_send_raw_request(bus->ctx, request, (int)sizeof(request));
    if (ret < 0) {
        ret = modbus_bus_map_error();
    } else if (ret != 8) {
        /* RTU 广播帧应为地址+功能码+数据+CRC，共 8 字节。 */
        ret = MODBUS_BUS_ERR_IO;
    } else {
        ret = MODBUS_BUS_OK;
    }

    modbus_bus_unlock(bus);
    return ret;
}

/*
 * 自定义功能码也必须经过统一的地址、功能码、异常响应和长度校验。
 * request_data 不包含地址、功能码和 CRC；response_data 返回完整 RTU 帧。
 */
int modbus_bus_raw_transaction(struct modbus_bus *bus,
                               struct modbus_raw_request *request)
{
    uint8_t frame[MODBUS_MAX_ADU_LENGTH];
    uint8_t response[MODBUS_MAX_ADU_LENGTH];
    int ret;

    if (request == NULL || request->response_data == NULL ||
        request->response_capacity == 0U ||
        request->expected_response_length < 4U ||
        request->expected_response_length > MODBUS_MAX_ADU_LENGTH ||
        request->response_capacity < request->expected_response_length ||
        !modbus_bus_valid_slave(request->slave_id) ||
        !modbus_bus_valid_function(request->function_code) ||
        request->request_length > (MODBUS_MAX_PDU_LENGTH - 1U)) {
        return MODBUS_BUS_ERR_INVALID;
    }
    if (request->request_length > 0U && request->request_data == NULL) {
        return MODBUS_BUS_ERR_INVALID;
    }

    ret = modbus_bus_lock(bus);
    if (ret != MODBUS_BUS_OK) {
        return ret;
    }

    /* 每次调用都先清零，避免失败后上层误用上一次响应长度。 */
    request->response_length = 0U;
    ret = modbus_bus_select_slave(bus, request->slave_id);
    if (ret == MODBUS_BUS_OK) {
        frame[0] = request->slave_id;
        frame[1] = request->function_code;
        if (request->request_length > 0U) {
            (void)memcpy(&frame[2], request->request_data,
                         request->request_length);
        }

        if (modbus_send_raw_request(
                bus->ctx, frame, (int)(request->request_length + 2U)) < 0) {
            ret = modbus_bus_map_error();
            g_bus_dbg_func = request->function_code; /* 调试捕获 */
            g_bus_dbg_resp_avail = 0;
        } else {
            int response_length = modbus_receive_confirmation_fixed(
                bus->ctx, response, (int)request->expected_response_length,
                request->function_code);
            if (response_length < 0) {
                ret = modbus_bus_map_error();
                g_bus_dbg_func = request->function_code; /* 调试捕获 */
                (void)memcpy(g_bus_dbg_resp, response, sizeof(g_bus_dbg_resp));
                g_bus_dbg_resp_avail = 1;
            } else if (response_length > (int)request->response_capacity) {
                ret = MODBUS_BUS_ERR_INVALID;
            } else if (response[1] ==
                       (uint8_t)(request->function_code | 0x80U)) {
                /* 固定确认接口已经校验异常帧，这里只转换为设备错误。 */
                ret = MODBUS_BUS_ERR_DEVICE;
            } else if (response_length !=
                       (int)request->expected_response_length ||
                       response[0] != request->slave_id ||
                       response[1] != request->function_code) {
                ret = MODBUS_BUS_ERR_PROTOCOL;
            } else {
                /* CRC 已由 libmodbus 的 RTU 后端校验，这里复制完整响应帧。 */
                (void)memcpy(request->response_data, response,
                             (size_t)response_length);
                request->response_length = (uint16_t)response_length;
            }
        }
    }

    /* 无论发送、接收还是协议校验如何结束，都必须释放整笔事务的锁。 */
    modbus_bus_unlock(bus);
    return ret;
}