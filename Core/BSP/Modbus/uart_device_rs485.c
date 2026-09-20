/**
 * @file    uart_device_rs485.c
 * @brief   RS485 UART 设备后端（libmodbus RTU）
 */
#include "uart_device.h"

#include "errno.h"

#include "bsp_rs485.h"

/**
 * @brief  RS485 串口设备初始化（uart_device 适配）
 */
/* libmodbus 的初始化参数在此适配到 BSP；自动收发硬件无需控制 DE/RE。 */
static int RS485Serial_Init(struct UART_Device *pDev, int baud, char parity, int data_bit, int stop_bit)
{
    (void)pDev;
    (void)parity;
    (void)data_bit;
    (void)stop_bit;
    return BSP_Rs485_SetBaud((uint32_t)baud);
}

/**
 * @brief  RS485 串口设备发送
 */
/* 发送函数只负责调用 BSP，超时单位由 BSP 配置保持一致。 */
static int RS485Serial_Send(struct UART_Device *pDev, uint8_t *datas, uint32_t len, int timeout)
{
    (void)pDev;
    return (BSP_Rs485_Send(datas, (uint16_t)len, (uint32_t)timeout) == 0) ? 0 : -1;
}

/**
 * @brief  RS485 串口设备收字节
 */
/* 单字节接收的超时错误必须保留为 ETIMEDOUT，供总线层区分超时和 I/O 错误。 */
static int RS485Serial_RecvByte(struct UART_Device *pDev, uint8_t *pData, int timeout)
{
    int ret;

    (void)pDev;
    ret = BSP_Rs485_RecvByte(pData, (uint32_t)timeout);
    if (ret == 0) {
        return 0;
    }

    /*
     * BSP 层保留了 HAL_TIMEOUT 语义。这里转换成 libmodbus 约定的 errno，
     * 这样总线层才能把超时和普通 UART/IO 错误区分开。
     */
    errno = (ret == -2) ? ETIMEDOUT : EIO;
    return -1;
}

/**
 * @brief  RS485 串口设备清缓冲
 */
static int RS485Serial_Flush(struct UART_Device *pDev)
{
    (void)pDev;
    return BSP_Rs485_Flush();
}

struct UART_Device g_rs485_dev = {
    "rs485",
    RS485Serial_Init,
    RS485Serial_Send,
    RS485Serial_RecvByte,
    RS485Serial_Flush,
};
