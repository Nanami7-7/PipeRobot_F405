/**
 * @file    bsp_rs485.c
 * @brief   USART3 + 自动收发 TTL-RS485 驱动
 */
#include "bsp_rs485_conf.h"
#include "bsp_rs485.h"

#include "main.h"
#include "cmsis_os2.h"

#include <string.h>

static osMutexId_t s_bus_mutex;

static void rs485_lock(void)
{
    if (s_bus_mutex != NULL) {
        (void)osMutexAcquire(s_bus_mutex, osWaitForever);
    }
}

static void rs485_unlock(void)
{
    if (s_bus_mutex != NULL) {
        (void)osMutexRelease(s_bus_mutex);
    }
}

void BSP_Rs485_Init(void)
{
    /* 自动收发芯片根据 UART TX 活动切换方向，不操作 DE/RE GPIO。 */
    if (s_bus_mutex == NULL) {
        s_bus_mutex = osMutexNew(NULL);
    }
}

void BSP_Rs485_SetRxMode(void)
{
    /* hardware-controlled direction: no software action */
}

void BSP_Rs485_SetTxMode(void)
{
    /* hardware-controlled direction: no software action */
}

int BSP_Rs485_SetBaud(uint32_t baud)
{
    int ret = HAL_ERROR;

    rs485_lock();
    if (HAL_UART_DeInit(&BSP_RS485_UART_HANDLE) == HAL_OK) {
        BSP_RS485_UART_HANDLE.Init.BaudRate = baud;
        if (HAL_UART_Init(&BSP_RS485_UART_HANDLE) == HAL_OK) {
            ret = HAL_OK;
        }
    }
    rs485_unlock();

    return ret;
}

int BSP_Rs485_Send(const uint8_t *data, uint16_t len, uint32_t timeout)
{
    HAL_StatusTypeDef status;

    if ((data == NULL) || (len == 0U)) {
        return HAL_ERROR;
    }

    rs485_lock();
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

    if (data == NULL) {
        return -1;
    }

    rs485_lock();
    status = HAL_UART_Receive(&BSP_RS485_UART_HANDLE, data, 1U, timeout_ms);
    rs485_unlock();

    /*
     * 上层需要区分“等待超时”和“UART 硬件错误”。-2 专门表示超时，
     * 由 libmodbus 适配层转换为 ETIMEDOUT，避免所有错误都被误报成 EIO。
     */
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

    rs485_lock();
    while (HAL_UART_Receive(&BSP_RS485_UART_HANDLE, &dummy, 1U, 1U) == HAL_OK) {
        count++;
    }
    rs485_unlock();

    return count;
}
