/**
 * @file    host_motor_executor.h
 * @brief   平台无关的上位机电机 Executor 适配层。
 *
 * Executor 不重新实现队列，也不拥有 Worker 或 motor_base 的生命周期。
 * 它只负责生命周期检查、绑定现有 host_motor_worker，以及把 Job/Completion
 * 操作转发到 Worker。Worker 仍然是 Job 和 Completion 的唯一所有者。
 *
 * 该接口不依赖 HAL、FreeRTOS、UART 或具体设备协议。调用方应保证 Executor
 * 与绑定的 Worker 在同一个单所有者上下文中使用；本对象不提供线程安全。
 */
#ifndef HOST_MOTOR_EXECUTOR_H
#define HOST_MOTOR_EXECUTOR_H

#include <stdbool.h>

#include "host_motor_worker.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Executor 对象第一次使用前必须以零初始化状态开始。 */
#define HOST_MOTOR_EXECUTOR_INITIALIZER {0}

enum host_motor_executor_result {
    HOST_MOTOR_EXECUTOR_OK = 0,
    HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT = -1,
    HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED = -2,
    HOST_MOTOR_EXECUTOR_ERR_ALREADY_INITIALIZED = -3,
    HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND = -4,
    HOST_MOTOR_EXECUTOR_ERR_ALREADY_BOUND = -5,
    HOST_MOTOR_EXECUTOR_ERR_BUSY = -6,
    HOST_MOTOR_EXECUTOR_ERR_WORKER_NOT_INITIALIZED = -7
};

struct host_motor_executor {
    bool initialized;
    bool bound;

    /* 借用句柄；Executor 不创建、销毁或重置 Worker。 */
    struct host_motor_worker *worker;
};

/* 初始化 Executor；重复初始化不会覆盖当前绑定关系。 */
int host_motor_executor_init(struct host_motor_executor *executor);

/*
 * 解除绑定。Worker 必须已初始化且完全空闲；Executor 不会销毁 Worker。
 */
int host_motor_executor_unbind(struct host_motor_executor *executor);

/*
 * 销毁 Executor。成功后回到零初始化状态，可以再次 init。
 * 已绑定时必须先 unbind；该操作不会销毁绑定的 Worker。
 */
int host_motor_executor_deinit(struct host_motor_executor *executor);

/* 绑定一个已经初始化的 Worker。一个 Executor 同时只允许一个绑定对象。 */
int host_motor_executor_bind(
    struct host_motor_executor *executor,
    struct host_motor_worker *worker);

/*
 * 提交一个 Job。根据 Job 的 SAFETY 标志自动选择 Worker 的安全队列或普通
 * 队列；Worker 不接受不需要电机执行的 Job（例如 HEARTBEAT）。
 * Worker 层错误码原样返回。
 */
int host_motor_executor_submit(
    struct host_motor_executor *executor,
    const struct host_motor_job *job);

/* 执行一个 Job；安全队列优先由 Worker 保证。 */
int host_motor_executor_poll(struct host_motor_executor *executor);

/* 取出一个 Completion；安全 Completion 优先由 Worker 保证。 */
int host_motor_executor_pop_completion(
    struct host_motor_executor *executor,
    struct host_motor_completion *completion);

#ifdef __cplusplus
}
#endif

#endif /* HOST_MOTOR_EXECUTOR_H */
