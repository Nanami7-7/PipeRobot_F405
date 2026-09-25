/**
 * @file    host_runtime.h
 * @brief   STM32 主机电机服务运行时胶水层。
 *
 * 本模块把平台无关的 host_service 与 USART1 DMA+IDLE 适配层连接起来，
 * 但不把 HAL、FreeRTOS 或 UART 细节带入协议和业务分发模块。
 */
#ifndef HOST_RUNTIME_H
#define HOST_RUNTIME_H

#include <stdint.h>

#include "host_service.h"
#include "host_transport_stm32.h"

#ifdef __cplusplus
extern "C" {
#endif

enum host_runtime_error {
    HOST_RUNTIME_OK = 0,
    HOST_RUNTIME_STATUS_DROPPED = 1,
    HOST_RUNTIME_ERR_INVALID_ARGUMENT = -1,
    HOST_RUNTIME_ERR_NOT_INITIALIZED = -2,
    HOST_RUNTIME_ERR_ALREADY_INITIALIZED = -3
};

struct host_runtime {
    struct host_service service;
    struct host_transport_stm32 transport_stm32;
    uint8_t initialized;
    int last_error;
};

/*
 * 初始化主机业务服务、USART1 DMA+IDLE 适配层并启动接收。
 * axes 数组由调用者拥有；NULL 元素表示对应电机当前不可用。
 */
int host_runtime_init(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms);

/*
 * 停止并解除 USART1 适配层。调用前必须停止使用该运行时的任务。
 */
int host_runtime_deinit(struct host_runtime *runtime);

/*
 * 在主机任务上下文执行一次完整轮询：
 * 1. 交接 DMA/IDLE 收到的字节块；
 * 2. 分发协议请求并执行电机公共 API；
 * 3. 尝试发送一帧待发送响应或状态上报。
 */
int host_runtime_poll(struct host_runtime *runtime, uint32_t now_ms);

int host_runtime_last_error(const struct host_runtime *runtime);

#ifdef __cplusplus
}
#endif

#endif /* HOST_RUNTIME_H */