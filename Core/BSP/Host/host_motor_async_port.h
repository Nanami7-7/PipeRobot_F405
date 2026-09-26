/**
 * @file    host_motor_async_port.h
 * @brief   HostTask 与 MotorControlTask 之间的 FreeRTOS 电机 Job 端口。
 *
 * 本端口只负责跨任务搬运 Job/Completion。真正的电机调用在
 * host_motor_async_port_process_one() 所在的 MotorControlTask 上下文执行，
 * 因此不会把非线程安全的 host_motor_worker 暴露给 HostTask。
 *
 * 端口生命周期约定：初始化、处理和释放期间，调用方必须保证不会在
 * host_motor_async_port_deinit() 期间继续提交或消费队列；通常应先停止
 * HostTask/MotorControlTask，再执行 deinit。端口不在 Modbus 事务期间持有
 * FreeRTOS 锁，也不把软件停止宣称为硬件急停。
 */
#ifndef HOST_MOTOR_ASYNC_PORT_H
#define HOST_MOTOR_ASYNC_PORT_H

#include <stdbool.h>
#include <stddef.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "host_motor_port.h"
#include "host_motor_worker.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY
#define HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY 8U
#endif

#ifndef HOST_MOTOR_ASYNC_SAFETY_QUEUE_CAPACITY
#define HOST_MOTOR_ASYNC_SAFETY_QUEUE_CAPACITY 4U
#endif

#ifndef HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY
#define HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY \
    (HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY + \
     HOST_MOTOR_ASYNC_SAFETY_QUEUE_CAPACITY)
#endif

#define HOST_MOTOR_ASYNC_PORT_INITIALIZER {0}

struct host_motor_async_port {
    bool initialized;
    bool executing;
    bool pending_completion_valid;

    /*
     * 安全 Job 在当前 Modbus 事务期间到达时，先记录一个延迟取消请求。
     * MotorControlTask 完成当前事务后，必须在取下一笔普通 Job 之前应用
     * 该请求，避免停止已排队但尚未执行的运动。
     */
    bool pending_cancel_valid;
    enum host_motor_job_cancel_reason pending_cancel_reason;
    struct host_motor_worker_cancel_filter pending_cancel_filter;

    QueueHandle_t normal_queue;
    QueueHandle_t safety_queue;
    QueueHandle_t completion_queue;

    /* 只保护端口状态和 pending Completion；不覆盖电机事务。 */
    SemaphoreHandle_t mutex;

    /* 仅由 MotorControlTask 使用；不跨任务暴露。 */
    struct host_motor_worker worker;
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];

    /* 当上层 Completion 队列暂满时保留一笔结果，禁止静默丢失。 */
    struct host_motor_completion pending_completion;
    int last_error;

    /* HostTask 只通过该窄接口访问队列。 */
    struct host_motor_job_port port;
};

int host_motor_async_port_init(
    struct host_motor_async_port *port,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT]);

/* 只有所有相关任务停止、队列和 Completion 均为空时才能释放。 */
int host_motor_async_port_deinit(struct host_motor_async_port *port);

/* 在 MotorControlTask 中执行至多一笔 Job；安全队列优先。 */
int host_motor_async_port_process_one(struct host_motor_async_port *port);

bool host_motor_async_port_is_initialized(
    const struct host_motor_async_port *port);

#ifdef __cplusplus
}
#endif

#endif /* HOST_MOTOR_ASYNC_PORT_H */