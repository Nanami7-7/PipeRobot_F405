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
/*
 * libmodbus 会在 modbus_connect() 阶段再次调用 Init。BSP 初始化是幂等的，
 * 因此这里既能完成首次配置，也能校验后续传入的串口参数没有被改变。
 */
static int RS485Serial_Init(struct UART_Device *pDev, int baud, char parity,
                            int data_bit, int stop_bit)
{
    int ret;

    (void)pDev;
    ret = BSP_Rs485_Init((uint32_t)baud, parity,
                         (uint8_t)data_bit, (uint8_t)stop_bit);
    if (ret == BSP_RS485_OK) {
        return 0;
    }

    /* 不支持的串口格式属于参数错误，其余情况属于底层 I/O 初始化失败。 */
    errno = (ret == BSP_RS485_ERR_INVALID) ? EINVAL : EIO;
    return -1;
}

/**
 * @brief  RS485 串口设备发送
 */
/* 发送函数只负责调用 BSP，超时单位为毫秒。 */
static int RS485Serial_Send(struct UART_Device *pDev, uint8_t *datas,
                            uint32_t len, int timeout)
{
    (void)pDev;
    if (len > UINT16_MAX) {
        errno = EINVAL;
        return -1;
    }

    return (BSP_Rs485_Send(datas, (uint16_t)len, (uint32_t)timeout) == 0)
               ? 0
               : -1;
}

/**
 * @brief  RS485 串口设备收字节
 */
/* 单字节接收的超时错误必须保留为 ETIMEDOUT，供总线层区分超时和 I/O 错误。 */
static int RS485Serial_RecvByte(struct UART_Device *pDev, uint8_t *pData,
                                int timeout)
{
    int ret;

    (void)pDev;
    ret = BSP_Rs485_RecvByte(pData, (uint32_t)timeout);
    if (ret == 0) {
        return 0;
    }

    /* BSP 层保留 HAL_TIMEOUT 语义，其他错误统一转换成 EIO。 */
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
