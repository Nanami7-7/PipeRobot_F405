/**
 * @file    bsp_rs485_stm32.h
 * @brief   RS485 与 STM32 HAL 回调之间的私有接口
 */
#ifndef BSP_RS485_STM32_H
#define BSP_RS485_STM32_H

#include "stm32f4xx_hal.h"

/* 由统一 HAL 回调入口调用；函数只记录事件并唤醒接收任务。 */
void BSP_Rs485_OnRxEvent(UART_HandleTypeDef *huart,
                         uint16_t size,
                         HAL_UART_RxEventTypeTypeDef event_type);
void BSP_Rs485_OnUartError(UART_HandleTypeDef *huart);

#endif /* BSP_RS485_STM32_H */
