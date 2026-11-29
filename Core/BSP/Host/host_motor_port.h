/**
 * @file    host_motor_port.h
 * @brief   Host Service 与电机 Job 执行器之间的窄端口契约。
 *
 * 端口只传递值语义 Job/Completion，不暴露电机设备协议细节。本文件同时
 * 提供一个过渡用同步端口：submit 在调用上下文中借助现有 Executor/Worker
 * 立即执行一笔 Job，并暂存一个 Completion。它不是跨任务队列，也不具备
 * 线程安全；真正跨任务时应替换为 RTOS 队列端口。
 */
#ifndef HOST_MOTOR_PORT_H
#define HOST_MOTOR_PORT_H

#include <stdbool.h>
#include <stddef.h>

#include "host_motor_executor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 端口对象和同步端口上下文均须以零初始化状态开始。 */
#define HOST_MOTOR_JOB_PORT_INITIALIZER {0}
#define HOST_MOTOR_SYNC_PORT_INITIALIZER {0}

enum host_motor_port_result {
    HOST_MOTOR_PORT_OK = 0,
    HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT = -1,
    HOST_MOTOR_PORT_ERR_NOT_INITIALIZED = -2,
    HOST_MOTOR_PORT_ERR_NOT_BOUND = -3,
    HOST_MOTOR_PORT_ERR_BUSY = -4,
    HOST_MOTOR_PORT_ERR_QUEUE_FULL = -5,
    HOST_MOTOR_PORT_ERR_COMPLETION_FULL = -6,
    HOST_MOTOR_PORT_ERR_EMPTY = -7,
    HOST_MOTOR_PORT_ERR_INVALID_JOB = -8,
    HOST_MOTOR_PORT_ERR_EXECUTION = -9,
    HOST_MOTOR_PORT_ERR_NOT_SUPPORTED = -10
};

/*
 * 端口实现必须遵守以下语义：
 * - submit 成功只表示 Job 已被接受，不表示电机操作成功；执行结果必须
 *   以对应 Completion 为准。同步端口会在 submit 返回前暂存 Completion，
 *   真正异步端口则可在后续调度周期发布 Completion；
 * - submit_safety 与 submit 使用相同的 Job/Completion 契约，但实现应将 Job
 *   送入安全优先路径；
 * - pop_completion 没有结果时返回 ERR_EMPTY，且不得改写输出对象；
 * - cancel_pending 只取消尚未开始的任务，不影响正在执行的事务或已产生的
 *   Completion。若实现不支持取消，可返回 ERR_NOT_SUPPORTED 并将数量置零。
 *
 * 端口调用是否可并发由具体实现决定。下方同步端口仅供单一调用上下文，
 * 不得由 HostTask 与 MotorControlTask 并发共享。
 */
struct host_motor_job_port_ops {
    int (*submit)(void *context, const struct host_motor_job *job);
    int (*submit_safety)(void *context, const struct host_motor_job *job);
    int (*pop_completion)(
        void *context, struct host_motor_completion *completion);
    int (*cancel_pending)(
        void *context,
        enum host_motor_job_cancel_reason reason,
        const struct host_motor_worker_cancel_filter *filter,
        size_t *cancelled_count);
    /* 可选：查询是否已有待执行的安全 Job（例如 STOP/STOP_ALL）。用于让
     * 状态轮询为安全操作让出总线。为 NULL 表示实现不支持，视为无挂起。 */
    int (*has_pending_safety)(void *context, bool *pending);
};

struct host_motor_job_port {
    const struct host_motor_job_port_ops *ops;
    void *context;
};

/*
 * 同步过渡端口上下文。Executor/Worker 由调用方创建并拥有；本上下文只
 * 借用它们，且要求绑定的 Worker 在端口使用期间由本上下文独占访问。
 */
struct host_motor_sync_port {
    bool initialized;
    bool executing;
    bool completion_pending;
    struct host_motor_executor *executor;
    struct host_motor_completion completion;
};

/* 统一检查端口并转发操作。 */
int host_motor_job_port_submit(
    struct host_motor_job_port *port,
    const struct host_motor_job *job);
int host_motor_job_port_submit_safety(
    struct host_motor_job_port *port,
    const struct host_motor_job *job);
int host_motor_job_port_pop_completion(
    struct host_motor_job_port *port,
    struct host_motor_completion *completion);
int host_motor_job_port_cancel_pending(
    struct host_motor_job_port *port,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count);
/* 查询是否已有待执行的安全 Job。实现不支持时返回 NOT_SUPPORTED 并置
 * pending=false（调用方应把 NOT_SUPPORTED 当作「无挂起」处理）。 */
int host_motor_job_port_has_pending_safety(
    struct host_motor_job_port *port,
    bool *pending);

/*
 * 将一个已初始化、已绑定且完全空闲的 Executor 包装为同步端口。
 * port 和 sync_port 初次使用前均须为零初始化；成功后，调用方只能通过
 * 该端口访问所借用的 Executor/Worker。
 */
int host_motor_sync_port_init(
    struct host_motor_sync_port *sync_port,
    struct host_motor_job_port *port,
    struct host_motor_executor *executor);

/*
 * 解除同步端口。必须先取走暂存 Completion；底层 Executor/Worker 不会被
 * 销毁。调用方必须在解除端口后再解除 Executor 与 Worker 的绑定。
 */
int host_motor_sync_port_deinit(
    struct host_motor_sync_port *sync_port,
    struct host_motor_job_port *port);

#ifdef __cplusplus
}
#endif

#endif /* HOST_MOTOR_PORT_H */
