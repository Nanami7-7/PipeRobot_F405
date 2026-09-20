/**
 * @file    bsp_rs485.c
 * @brief   USART3 + 自动收发 TTL-RS485 驱动
 */
#include "bsp_rs485_conf.h"
#include "bsp_rs485.h"

#include "main.h"
#include "cmsis_os2.h"

#include <stdbool.h>
#include <string.h>

static osMutexId_t s_bus_mutex;
static bool s_initialized;

/*
 * 串口初始化只在系统启动阶段执行；运行期间的收发操作必须先持有这把锁。
 * 不能在锁不存在时继续访问 UART，否则会掩盖“未初始化”的真实错误。
 */
static int rs485_lock(void)
{
    if (s_bus_mutex == NULL) {
        return BSP_RS485_ERR_NOT_INITIALIZED;
    }

    return osMutexAcquire(s_bus_mutex, osWaitForever) == osOK
               ? BSP_RS485_OK
               : BSP_RS485_ERR_MUTEX;
}

static void rs485_unlock(void)
{
    if (s_bus_mutex != NULL) {
        (void)osMutexRelease(s_bus_mutex);
    }
}

/* 当前板级自动收发转换器固定按 19200 8N1 使用，其他格式必须显式拒绝。 */
static bool rs485_format_supported(uint32_t baudrate, char parity,
                                   uint8_t data_bits, uint8_t stop_bits)
{
    return baudrate == BSP_RS485_MODBUS_BAUD &&
           parity == BSP_RS485_MODBUS_PARITY &&
           data_bits == BSP_RS485_MODBUS_DATA_BITS &&
           stop_bits == BSP_RS485_MODBUS_STOP_BITS;
}

/* 判断 CubeMX 已经写入的 HAL 配置是否与 Modbus 端点配置一致。 */
static bool rs485_uart_config_matches(uint32_t baudrate)
{
    return BSP_RS485_UART_HANDLE.Instance == USART3 &&
           BSP_RS485_UART_HANDLE.Init.BaudRate == baudrate &&
           BSP_RS485_UART_HANDLE.Init.WordLength == UART_WORDLENGTH_8B &&
           BSP_RS485_UART_HANDLE.Init.StopBits == UART_STOPBITS_1 &&
           BSP_RS485_UART_HANDLE.Init.Parity == UART_PARITY_NONE &&
           BSP_RS485_UART_HANDLE.Init.Mode == UART_MODE_TX_RX &&
           BSP_RS485_UART_HANDLE.Init.HwFlowCtl == UART_HWCONTROL_NONE &&
           BSP_RS485_UART_HANDLE.Init.OverSampling == UART_OVERSAMPLING_16;
}

/* 将固定的 19200 8N1 配置真正写入 HAL，而不是只在上层保存参数。 */
static int rs485_apply_uart_config(uint32_t baudrate)
{
    if (HAL_UART_DeInit(&BSP_RS485_UART_HANDLE) != HAL_OK) {
        return BSP_RS485_ERR_UART;
    }

    BSP_RS485_UART_HANDLE.Init.BaudRate = baudrate;
    BSP_RS485_UART_HANDLE.Init.WordLength = UART_WORDLENGTH_8B;
    BSP_RS485_UART_HANDLE.Init.StopBits = UART_STOPBITS_1;
    BSP_RS485_UART_HANDLE.Init.Parity = UART_PARITY_NONE;
    BSP_RS485_UART_HANDLE.Init.Mode = UART_MODE_TX_RX;
    BSP_RS485_UART_HANDLE.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    BSP_RS485_UART_HANDLE.Init.OverSampling = UART_OVERSAMPLING_16;

    return HAL_UART_Init(&BSP_RS485_UART_HANDLE) == HAL_OK
               ? BSP_RS485_OK
               : BSP_RS485_ERR_UART;
}

int BSP_Rs485_Init(uint32_t baudrate, char parity,
                   uint8_t data_bits, uint8_t stop_bits)
{
    /* 自动收发芯片根据 UART TX 活动切换方向，不操作 DE/RE GPIO。 */
    if (!rs485_format_supported(baudrate, parity, data_bits, stop_bits)) {
        return BSP_RS485_ERR_INVALID;
    }

    /* osMutexNew 只能在内核初始化后调用；失败必须向 Board 层返回。 */
    if (s_bus_mutex == NULL) {
        s_bus_mutex = osMutexNew(NULL);
        if (s_bus_mutex == NULL) {
            return BSP_RS485_ERR_MUTEX;
        }
    }

    /* CubeMX 通常已经完成一次初始化；配置一致时不重复 DeInit/Init。 */
    if (!rs485_uart_config_matches(baudrate)) {
        int ret = rs485_apply_uart_config(baudrate);
        if (ret != BSP_RS485_OK) {
            return ret;
        }
    }

    s_initialized = true;
    return BSP_RS485_OK;
}

void BSP_Rs485_SetRxMode(void)
{
    /* 自动收发硬件控制方向，软件不需要切换 DE/RE。 */
}

void BSP_Rs485_SetTxMode(void)
{
    /* 自动收发硬件控制方向，软件不需要切换 DE/RE。 */
}

int BSP_Rs485_SetBaud(uint32_t baud)
{
    /* 当前硬件只接受固定的 19200 8N1；该接口保留给 UART 适配层使用。 */
    return BSP_Rs485_Init(baud, BSP_RS485_MODBUS_PARITY,
                          BSP_RS485_MODBUS_DATA_BITS,
                          BSP_RS485_MODBUS_STOP_BITS);
}

int BSP_Rs485_Send(const uint8_t *data, uint16_t len, uint32_t timeout)
{
    HAL_StatusTypeDef status;

    if ((data == NULL) || (len == 0U) || !s_initialized) {
        return HAL_ERROR;
    }

    if (rs485_lock() != BSP_RS485_OK) {
        return HAL_ERROR;
    }

    /* HAL_UART_Transmit() 的阻塞模式会等待最后一个字节发送完成。 */
    status = HAL_UART_Transmit(&BSP_RS485_UART_HANDLE,
                               (uint8_t *)data,
                               len,
                               timeout);
    rs485_unlock();

    return status;
}

int BSP_Rs485_SendString(const char *str)
{
    if (str == NULL) {
        return HAL_ERROR;
    }

    return BSP_Rs485_Send((const uint8_t *)str, (uint16_t)strlen(str), 100U);
}

int BSP_Rs485_RecvByte(uint8_t *data, uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;

    if ((data == NULL) || !s_initialized) {
        return -1;
    }

    if (rs485_lock() != BSP_RS485_OK) {
        return -1;
    }

    status = HAL_UART_Receive(&BSP_RS485_UART_HANDLE, data, 1U, timeout_ms);
    rs485_unlock();

    /* 上层需要区分“等待超时”和“UART 硬件错误”。 */
    if (status == HAL_OK) {
        return 0;
    }
    if (status == HAL_TIMEOUT) {
        return -2;
    }
    return -1;
}

int BSP_Rs485_Flush(void)
{
    uint8_t dummy;
    int count = 0;

    if (!s_initialized || rs485_lock() != BSP_RS485_OK) {
        return -1;
    }

    /* 1 ms 只用于快速清理已经到达的残留字节，不作为事务超时。 */
    while (HAL_UART_Receive(&BSP_RS485_UART_HANDLE, &dummy, 1U, 1U) == HAL_OK) {
        count++;
    }
    rs485_unlock();

    return count;
}
