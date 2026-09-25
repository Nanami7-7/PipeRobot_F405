/**
 * @file    host_motor_worker.h
 * @brief   上位机电机 Job 的固定容量 Worker 队列。
 *
 * Worker 只拥有借用的 motor_base 句柄，不拥有电机对象生命周期。
 * 它提供安全队列优先、普通 Job 取消以及 Completion 发布边界，
 * 不依赖 FreeRTOS、UART、HAL 或设备专属协议。
 */
#ifndef HOST_MOTOR_WORKER_H
#define HOST_MOTOR_WORKER_H

#include <stdbool.h>
#include <stddef.h>

#include "host_motor_job.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 容量可在构建时覆盖；容量同时约束待处理 Job 和未消费 Completion。 */
#ifndef HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY
#define HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY 4U
#endif

#ifndef HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY
#define HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY 4U
#endif

enum host_motor_worker_result {
    HOST_MOTOR_WORKER_OK = 0,
    HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT = -1,
    HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED = -2,
    HOST_MOTOR_WORKER_ERR_QUEUE_FULL = -3,
    HOST_MOTOR_WORKER_ERR_EMPTY = -4,
    HOST_MOTOR_WORKER_ERR_COMPLETION_FULL = -5,
    HOST_MOTOR_WORKER_ERR_BUSY = -6,
    HOST_MOTOR_WORKER_ERR_INVALID_JOB = -7,
    HOST_MOTOR_WORKER_ERR_EXECUTION = -8
};

struct host_motor_worker {
    bool initialized;
    bool executing;

    /* 借用句柄；Worker 不负责创建或释放 motor_base。 */
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];

    struct host_motor_job normal_jobs[HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY];
    size_t normal_head;
    size_t normal_tail;
    size_t normal_count;

    struct host_motor_job safety_jobs[HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY];
    size_t safety_head;
    size_t safety_tail;
    size_t safety_count;

    /* 安全 Completion 独立排队，避免普通 Completion 堵塞安全反馈。 */
    struct host_motor_completion
        normal_completions[HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY];
    size_t normal_completion_head;
    size_t normal_completion_tail;
    size_t normal_completion_count;

    struct host_motor_completion
        safety_completions[HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY];
    size_t safety_completion_head;
    size_t safety_completion_tail;
    size_t safety_completion_count;

    int last_error;
};

/* axes[0..2] 是借用的稳定句柄；元素可以为 NULL，表示轴尚未初始化。 */
int host_motor_worker_init(
    struct host_motor_worker *worker,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT]);

/* 只允许在没有任务、Completion 和在途执行时销毁。 */
int host_motor_worker_deinit(struct host_motor_worker *worker);

/* 普通 Job 不得包含安全操作；安全 Job 必须单独提交。 */
int host_motor_worker_submit(
    struct host_motor_worker *worker,
    const struct host_motor_job *job);

int host_motor_worker_submit_safety(
    struct host_motor_worker *worker,
    const struct host_motor_job *job);

/*
 * 处理一笔 Job。安全队列优先于普通队列。
 * 电机错误写入 Completion->motor_result，函数返回值只表示 Worker 是否完成
 * 了出队、执行和 Completion 入队这一调度动作。
 */
int host_motor_worker_process_one(struct host_motor_worker *worker);

/* 安全操作调用此函数清空尚未开始执行的普通 Job。 */
int host_motor_worker_cancel_pending(
    struct host_motor_worker *worker,
    enum host_motor_job_cancel_reason reason,
    size_t *cancelled_count);

/* 安全 Completion 优先返回；没有 Completion 时返回 HOST_MOTOR_WORKER_ERR_EMPTY。 */
int host_motor_worker_pop_completion(
    struct host_motor_worker *worker,
    struct host_motor_completion *completion);

bool host_motor_worker_is_idle(const struct host_motor_worker *worker);
size_t host_motor_worker_pending_normal(
    const struct host_motor_worker *worker);
size_t host_motor_worker_pending_safety(
    const struct host_motor_worker *worker);
size_t host_motor_worker_pending_completions(
    const struct host_motor_worker *worker);

#ifdef __cplusplus
}
#endif

#endif /* HOST_MOTOR_WORKER_H */
