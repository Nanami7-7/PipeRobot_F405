/**
 * @file    bsp_rs485.h
 * @brief   USART3 + 自动收发 TTL-RS485 适配层
 */
#ifndef BSP_RS485_H
#define BSP_RS485_H

#include <stdint.h>

/**
 * @brief  初始化 RS485 驱动资源
 * @note   自动收发转换器不需要软件控制 DE/RE；该函数只创建总线互斥锁。
 *         必须在 osKernelInitialize() 之后调用。
 */
void BSP_Rs485_Init(void);

/* 保留统一接口；自动收发硬件下这两个函数为空操作。 */
void BSP_Rs485_SetRxMode(void);
void BSP_Rs485_SetTxMode(void);

/**
 * @brief  发送数据。HAL_UART_Transmit 返回前会等待发送完成（TC）。
 */
int BSP_Rs485_Send(const uint8_t *data, uint16_t len, uint32_t timeout);

int BSP_Rs485_SendString(const char *str);

/**
 * @brief  设置 USART3 波特率。
 * @note   该操作会重新初始化 UART，不能在正在进行 Modbus 事务时调用。
 */
int BSP_Rs485_SetBaud(uint32_t baud);

int BSP_Rs485_RecvByte(uint8_t *data, uint32_t timeout_ms);
int BSP_Rs485_Flush(void);

#endif /* BSP_RS485_H */
