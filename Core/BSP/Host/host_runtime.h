/**
 * @file    host_runtime.h
 * @brief   STM32 主机电机服务运行时胶水层。
 *
 * 本模块把平台无关的 host_service、单所有者电机 Worker 和 USART1 DMA+IDLE
 * 适配层连接起来。当前运行时使用同步 Job Port 作为迁移适配器；它不是
 * 跨 FreeRTOS 任务的真正异步队列。
 */
#ifndef HOST_RUNTIME_H
#define HOST_RUNTIME_H

#include <stdint.h>

#include "host_motor_executor.h"
#include "host_motor_port.h"
#include "host_motor_worker.h"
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
    /* 当前运行时拥有 Worker/Executor/Port；Worker 仅由当前单一轮询上下文访问。 */
    struct host_motor_worker motor_worker;
    struct host_motor_executor motor_executor;
    struct host_motor_job_port motor_job_port;
    struct host_motor_sync_port motor_sync_port;

    struct host_service service;
    struct host_transport_stm32 transport_stm32;

    /* 部分初始化失败时保留各层生命周期状态，允许调用 deinit 重试清理。 */
    uint8_t worker_ready;
    uint8_t executor_ready;
    uint8_t executor_bound;
    uint8_t sync_port_ready;
    uint8_t transport_ready;
    uint8_t initialized;
    int last_error;
};

/*
 * 初始化 Worker、同步 Port、Host Service 与 USART1 DMA+IDLE 适配层并启动接收。
 * axes 数组由调用者拥有；NULL 元素表示对应电机当前不可用。
 * runtime 必须是静态存储对象或先以 {0} 初始化。
 */
int host_runtime_init(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms);

/*
 * 停止并按依赖逆序解除 USART1、Port、Executor 和 Worker。
 * 调用前必须停止所有使用该运行时的任务；部分 init 失败后也可调用以重试回滚。
 */
int host_runtime_deinit(struct host_runtime *runtime);

/*
 * 在当前唯一的 Host Runtime 轮询上下文执行一次完整轮询：
 * 1. 交接 DMA/IDLE 收到的字节块；
 * 2. 准备并通过同步 Job Port 执行电机命令及状态采样；
 * 3. 尝试发送待发送响应或状态上报。
 * 该阶段不等于 HostTask 与 MotorControlTask 之间的真正异步通信。
 */
int host_runtime_poll(struct host_runtime *runtime, uint32_t now_ms);

int host_runtime_last_error(const struct host_runtime *runtime);

#ifdef __cplusplus
}
#endif

#endif /* HOST_RUNTIME_H */
