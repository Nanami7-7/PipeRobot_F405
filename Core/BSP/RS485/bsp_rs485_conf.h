/**
 * @file    bsp_rs485_conf.h
 * @brief   RS485 硬件与 USART3 配置
 */
#ifndef BSP_RS485_CONF_H
#define BSP_RS485_CONF_H

#include "usart.h"

/* USART3: PB10 = TX, PB11 = RX; 外接自动收发 TTL-RS485 转换器。 */
#define BSP_RS485_UART_HANDLE       huart3
#define BSP_RS485_DEVICE_NAME       "rs485"

#define BSP_RS485_MODBUS_BAUD       19200U
#define BSP_RS485_MODBUS_PARITY     'N'
#define BSP_RS485_MODBUS_DATA_BITS  8U
#define BSP_RS485_MODBUS_STOP_BITS  1U

/* USART3 RX 使用循环 DMA；实际事务仍由 libmodbus 同步完成。 */
#define BSP_RS485_RX_DMA_BUFFER_SIZE 512U
#define BSP_RS485_RX_RING_SIZE       1024U
#define BSP_RS485_DMA_STOP_TIMEOUT_MS 10U

/*
 * 19200 波特率下的 Modbus RTU 接收时序。响应超时覆盖整帧等待，
 * 字节超时用于判断帧内两个字节之间是否已经出现异常间隔。
 */
#define BSP_RS485_MODBUS_RESPONSE_TIMEOUT_MS  500U
#define BSP_RS485_MODBUS_BYTE_TIMEOUT_MS      5U

#endif /* BSP_RS485_CONF_H */
