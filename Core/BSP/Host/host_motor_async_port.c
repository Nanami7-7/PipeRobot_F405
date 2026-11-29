/**
 * @file    host_motor_async_port.c
 * @brief   FreeRTOS Job/Completion 端口实现。
 */
#include "host_motor_async_port.h"

#include <string.h>

static int map_worker_result(int result)
{
    switch (result) {
    case HOST_MOTOR_WORKER_OK:
        return HOST_MOTOR_PORT_OK;
    case HOST_MOTOR_WORKER_ERR_QUEUE_FULL:
        return HOST_MOTOR_PORT_ERR_QUEUE_FULL;
    case HOST_MOTOR_WORKER_ERR_EMPTY:
        return HOST_MOTOR_PORT_ERR_EMPTY;
    case HOST_MOTOR_WORKER_ERR_COMPLETION_FULL:
        return HOST_MOTOR_PORT_ERR_COMPLETION_FULL;
    case HOST_MOTOR_WORKER_ERR_BUSY:
        return HOST_MOTOR_PORT_ERR_BUSY;
    case HOST_MOTOR_WORKER_ERR_INVALID_JOB:
        return HOST_MOTOR_PORT_ERR_INVALID_JOB;
    case HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT:
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    case HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED:
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    case HOST_MOTOR_WORKER_ERR_EXECUTION:
    default:
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    }
}

static bool async_port_is_ready(
    const struct host_motor_async_port *port)
{
    return port != NULL && port->initialized && port->mutex != NULL &&
           port->normal_queue != NULL && port->safety_queue != NULL &&
           port->completion_queue != NULL;
}

/*
 * The port mutex protects only the queue/lifecycle metadata.  It must never
 * be held while host_motor_worker_process_one() executes a motor transaction.
 */
static int async_lock(
    struct host_motor_async_port *port,
    TickType_t wait_ticks)
{
    if (port == NULL || port->mutex == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    return xSemaphoreTake(port->mutex, wait_ticks) == pdPASS
               ? HOST_MOTOR_PORT_OK
               : HOST_MOTOR_PORT_ERR_BUSY;
}

static void async_unlock(struct host_motor_async_port *port)
{
    if (port != NULL && port->mutex != NULL) {
        (void)xSemaphoreGive(port->mutex);
    }
}

static bool async_job_is_valid(const struct host_motor_job *job)
{
    return job != NULL && job->valid &&
           host_motor_job_operation_requires_motor(job->operation);
}

static int flush_pending_completion(struct host_motor_async_port *port)
{
    if (!port->pending_completion_valid) {
        return HOST_MOTOR_PORT_OK;
    }

    if (xQueueSend(port->completion_queue,
                   &port->pending_completion,
                   (TickType_t)0U) != pdPASS) {
        return HOST_MOTOR_PORT_ERR_COMPLETION_FULL;
    }

    port->pending_completion_valid = false;
    host_motor_completion_init(&port->pending_completion);
    return HOST_MOTOR_PORT_OK;
}

static int publish_completion(
    struct host_motor_async_port *port,
    const struct host_motor_completion *completion)
{
    if (xQueueSend(port->completion_queue,
                   completion,
                   (TickType_t)0U) == pdPASS) {
        return HOST_MOTOR_PORT_OK;
    }

    /* process_one() 不会在已有 pending 时执行下一笔 Job，因此这一槽位
     * 足以把“已接受 Job 必须有 Completion”的契约延续到下一轮。 */
    if (port->pending_completion_valid) {
        return HOST_MOTOR_PORT_ERR_COMPLETION_FULL;
    }

    port->pending_completion = *completion;
    port->pending_completion_valid = true;
    return HOST_MOTOR_PORT_OK;
}

static bool async_cancel_reason_is_valid(
    enum host_motor_job_cancel_reason reason)
{
    switch (reason) {
    case HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED:
    case HOST_MOTOR_JOB_CANCEL_WATCHDOG:
    case HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED:
        return true;
    case HOST_MOTOR_JOB_CANCEL_NONE:
    default:
        return false;
    }
}

static bool async_cancel_filter_is_valid(
    const struct host_motor_worker_cancel_filter *filter)
{
    return filter != NULL &&
           (!filter->match_axis ||
            (filter->axis <= HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT));
}

/* 与 host_motor_worker 的取消筛选保持相同的值语义。 */
static bool async_job_is_motion(const struct host_motor_job *job)
{
    if (job == NULL) {
        return false;
    }

    switch (job->operation) {
    case HOST_MOTOR_JOB_ENABLE:
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
    case HOST_MOTOR_JOB_SET_VELOCITY:
    case HOST_MOTOR_JOB_SET_DC_OUTPUT:
    case HOST_MOTOR_JOB_SET_VEHICLE:
        return true;
    case HOST_MOTOR_JOB_NONE:
    case HOST_MOTOR_JOB_DEVICE_INFO:
    case HOST_MOTOR_JOB_HEARTBEAT:
    case HOST_MOTOR_JOB_CLEAR_WATCHDOG:
    case HOST_MOTOR_JOB_DISABLE:
    case HOST_MOTOR_JOB_STOP:
    case HOST_MOTOR_JOB_STOP_ALL:
    case HOST_MOTOR_JOB_GET_STATUS:
    case HOST_MOTOR_JOB_GET_MODE:
    case HOST_MOTOR_JOB_SET_MODE:
    default:
        return false;
    }
}

static bool async_job_matches_cancel_filter(
    const struct host_motor_job *job,
    const struct host_motor_worker_cancel_filter *filter)
{
    if (job == NULL || filter == NULL) {
        return false;
    }
    if (filter->match_axis && job->axis != filter->axis) {
        return false;
    }
    if (filter->motion_only && !async_job_is_motion(job)) {
        return false;
    }
    return true;
}

static void async_make_cancelled_completion(
    const struct host_motor_job *job,
    enum host_motor_job_cancel_reason reason,
    struct host_motor_completion *completion)
{
    host_motor_completion_init(completion);
    completion->valid = true;
    completion->response_required = job->response_required;
    completion->source = job->source;
    completion->response_kind = job->response_kind;
    completion->operation = job->operation;
    completion->sequence = job->sequence;
    completion->command = job->command;
    completion->axis = job->axis;
    host_motor_completion_mark_cancelled(completion, reason);
}

static int async_restore_normal_jobs(
    struct host_motor_async_port *port,
    const struct host_motor_job *jobs,
    size_t job_count)
{
    size_t index;

    for (index = 0U; index < job_count; ++index) {
        if (xQueueSend(port->normal_queue, &jobs[index], (TickType_t)0U) !=
            pdPASS) {
            return HOST_MOTOR_PORT_ERR_EXECUTION;
        }
    }
    return HOST_MOTOR_PORT_OK;
}

static size_t async_completion_slots_available(
    const struct host_motor_async_port *port)
{
    size_t queued = (size_t)uxQueueMessagesWaiting(port->completion_queue);
    size_t capacity = (size_t)HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY;
    size_t available = queued < capacity ? capacity - queued : 0U;

    if (!port->pending_completion_valid) {
        ++available;
    }
    return available;
}

/* 调用者必须已经持有 port->mutex，且 port->executing 为 false。 */
static int async_cancel_queued_jobs_locked(
    struct host_motor_async_port *port,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    struct host_motor_job queued[HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY];
    size_t queued_count;
    size_t matching_count = 0U;
    size_t index;
    int ret;

    if (cancelled_count == NULL || !async_cancel_reason_is_valid(reason) ||
        !async_cancel_filter_is_valid(filter)) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    *cancelled_count = 0U;
    if (port->executing) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    queued_count = (size_t)uxQueueMessagesWaiting(port->normal_queue);
    if (queued_count > HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY) {
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    }

    for (index = 0U; index < queued_count; ++index) {
        if (xQueueReceive(port->normal_queue, &queued[index],
                          (TickType_t)0U) != pdPASS) {
            ret = async_restore_normal_jobs(port, queued, index);
            return ret == HOST_MOTOR_PORT_OK
                       ? HOST_MOTOR_PORT_ERR_EXECUTION
                       : ret;
        }
        if (async_job_matches_cancel_filter(&queued[index], filter)) {
            ++matching_count;
        }
    }

    /* 先做容量预检，确保不会移除 Job 后才发现 Completion 无处保存。 */
    if (matching_count > async_completion_slots_available(port)) {
        ret = async_restore_normal_jobs(port, queued, queued_count);
        return ret == HOST_MOTOR_PORT_OK
                   ? HOST_MOTOR_PORT_ERR_COMPLETION_FULL
                   : ret;
    }

    for (index = 0U; index < queued_count; ++index) {
        if (async_job_matches_cancel_filter(&queued[index], filter)) {
            struct host_motor_completion completion;

            async_make_cancelled_completion(&queued[index], reason,
                                            &completion);
            ret = publish_completion(port, &completion);
            if (ret != HOST_MOTOR_PORT_OK) {
                /* 预检已保证此分支不会发生；若底层队列实现异常，至少
                 * 保留明确错误，不把取消误报为成功。 */
                port->last_error = ret;
                return ret;
            }
            ++*cancelled_count;
        } else if (xQueueSend(port->normal_queue, &queued[index],
                              (TickType_t)0U) != pdPASS) {
            port->last_error = HOST_MOTOR_PORT_ERR_EXECUTION;
            return HOST_MOTOR_PORT_ERR_EXECUTION;
        }
    }

    return HOST_MOTOR_PORT_OK;
}

static void async_clear_pending_cancel(struct host_motor_async_port *port)
{
    port->pending_cancel_valid = false;
    port->pending_cancel_reason = HOST_MOTOR_JOB_CANCEL_NONE;
    memset(&port->pending_cancel_filter, 0,
           sizeof(port->pending_cancel_filter));
}

static int async_apply_pending_cancel_locked(
    struct host_motor_async_port *port)
{
    size_t cancelled_count;
    int ret;

    if (!port->pending_cancel_valid) {
        return HOST_MOTOR_PORT_OK;
    }
    ret = async_cancel_queued_jobs_locked(
        port, port->pending_cancel_reason, &port->pending_cancel_filter,
        &cancelled_count);
    if (ret == HOST_MOTOR_PORT_OK) {
        async_clear_pending_cancel(port);
    }
    return ret;
}

static bool async_get_safety_cancel_filter(
    const struct host_motor_job *job,
    enum host_motor_job_cancel_reason *reason,
    struct host_motor_worker_cancel_filter *filter)
{
    if (job == NULL || reason == NULL || filter == NULL) {
        return false;
    }

    memset(filter, 0, sizeof(*filter));
    filter->motion_only = true;
    *reason = job->source == HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY
                  ? HOST_MOTOR_JOB_CANCEL_WATCHDOG
                  : HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED;

    switch (job->operation) {
    case HOST_MOTOR_JOB_STOP:
        if (job->axis < 1U || job->axis > HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT) {
            return false;
        }
        filter->match_axis = true;
        filter->axis = job->axis;
        return true;
    case HOST_MOTOR_JOB_STOP_VEHICLE:
        filter->match_axis = true;
        filter->axis = 0;
        return true;
    case HOST_MOTOR_JOB_STOP_ALL:
        filter->match_axis = false;
        return true;
    case HOST_MOTOR_JOB_NONE:
    case HOST_MOTOR_JOB_DEVICE_INFO:
    case HOST_MOTOR_JOB_HEARTBEAT:
    case HOST_MOTOR_JOB_CLEAR_WATCHDOG:
    case HOST_MOTOR_JOB_ENABLE:
    case HOST_MOTOR_JOB_DISABLE:
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
    case HOST_MOTOR_JOB_SET_VELOCITY:
    case HOST_MOTOR_JOB_GET_STATUS:
    case HOST_MOTOR_JOB_GET_MODE:
    case HOST_MOTOR_JOB_SET_MODE:
    default:
        return false;
    }
}

static void make_infrastructure_completion(
    const struct host_motor_job *job,
    struct host_motor_completion *completion)
{
    host_motor_completion_init(completion);
    completion->valid = true;
    completion->response_required = job->response_required;
    completion->source = job->source;
    completion->response_kind = job->response_kind;
    completion->operation = job->operation;
    completion->sequence = job->sequence;
    completion->command = job->command;
    completion->axis = job->axis;
    completion->motor_result = MOTOR_ERR_IO;
}

static int async_submit(
    void *context,
    const struct host_motor_job *job,
    bool safety)
{
    struct host_motor_async_port *port =
        (struct host_motor_async_port *)context;
    QueueHandle_t queue;
    int ret;

    if (!async_job_is_valid(job)) {
        return HOST_MOTOR_PORT_ERR_INVALID_JOB;
    }
    if (!async_port_is_ready(port)) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    ret = async_lock(port, (TickType_t)0U);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    /* Re-check after taking the lock so a lifecycle transition cannot be
     * mistaken for a full queue. */
    if (!async_port_is_ready(port)) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    queue = safety ? port->safety_queue : port->normal_queue;
    ret = xQueueSend(queue, job, (TickType_t)0U) == pdPASS
              ? HOST_MOTOR_PORT_OK
              : HOST_MOTOR_PORT_ERR_QUEUE_FULL;
    async_unlock(port);
    return ret;
}

static int async_submit_normal(
    void *context,
    const struct host_motor_job *job)
{
    return async_submit(context, job, false);
}

static int async_submit_safety(
    void *context,
    const struct host_motor_job *job)
{
    struct host_motor_async_port *port =
        (struct host_motor_async_port *)context;
    struct host_motor_worker_cancel_filter filter;
    enum host_motor_job_cancel_reason reason;
    bool cancel_motion;
    int ret;

    if (!async_job_is_valid(job) ||
        !host_motor_job_operation_is_safety(job->operation)) {
        return HOST_MOTOR_PORT_ERR_INVALID_JOB;
    }
    if (!async_port_is_ready(port)) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    cancel_motion = async_get_safety_cancel_filter(job, &reason, &filter);
    ret = async_lock(port, (TickType_t)0U);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (!async_port_is_ready(port)) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    if (uxQueueMessagesWaiting(port->safety_queue) >=
        (UBaseType_t)HOST_MOTOR_ASYNC_SAFETY_QUEUE_CAPACITY) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_QUEUE_FULL;
    }

    /* 上一笔正在执行的停止请求会在当前事务结束后应用；在它应用前，
     * 不再接受第二个会改变取消范围的停止请求，避免丢失安全语义。 */
    if (port->pending_cancel_valid && cancel_motion) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    /* 执行中的事务不持有端口锁。将取消请求挂起，并先把安全 Job
     * 入队；process_one() 会在取下一笔 Job 前原子地清理普通队列。 */
    if (cancel_motion && port->executing) {
        ret = xQueueSend(port->safety_queue, job, (TickType_t)0U) == pdPASS
                  ? HOST_MOTOR_PORT_OK
                  : HOST_MOTOR_PORT_ERR_QUEUE_FULL;
        if (ret == HOST_MOTOR_PORT_OK) {
            port->pending_cancel_valid = true;
            port->pending_cancel_reason = reason;
            port->pending_cancel_filter = filter;
        }
        async_unlock(port);
        return ret;
    }

    /* 如果上一个事务刚结束但 MotorControlTask 尚未进入下一轮，先完成
     * 延迟取消；否则普通 Job 可能在新的安全 Job 之前继续留在队列中。 */
    if (port->pending_cancel_valid) {
        ret = async_apply_pending_cancel_locked(port);
        if (ret != HOST_MOTOR_PORT_OK) {
            async_unlock(port);
            return ret;
        }
    }

    if (cancel_motion) {
        size_t cancelled_count;

        ret = async_cancel_queued_jobs_locked(
            port, reason, &filter, &cancelled_count);
        if (ret != HOST_MOTOR_PORT_OK) {
            async_unlock(port);
            return ret;
        }
    }

    ret = xQueueSend(port->safety_queue, job, (TickType_t)0U) == pdPASS
              ? HOST_MOTOR_PORT_OK
              : HOST_MOTOR_PORT_ERR_QUEUE_FULL;
    async_unlock(port);
    return ret;
}

static int async_pop_completion(
    void *context,
    struct host_motor_completion *completion)
{
    struct host_motor_async_port *port =
        (struct host_motor_async_port *)context;
    int ret;

    if (completion == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (!async_port_is_ready(port)) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    ret = async_lock(port, (TickType_t)0U);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (!async_port_is_ready(port)) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    if (xQueueReceive(port->completion_queue,
                      completion,
                      (TickType_t)0U) == pdPASS) {
        /* 尝试把保留结果放回队列，使后续消费仍保持 FIFO。 */
        (void)flush_pending_completion(port);
        async_unlock(port);
        return HOST_MOTOR_PORT_OK;
    }

    if (port->pending_completion_valid) {
        *completion = port->pending_completion;
        port->pending_completion_valid = false;
        host_motor_completion_init(&port->pending_completion);
        async_unlock(port);
        return HOST_MOTOR_PORT_OK;
    }

    async_unlock(port);
    return HOST_MOTOR_PORT_ERR_EMPTY;
}

static int async_cancel_pending(
    void *context,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    struct host_motor_async_port *port =
        (struct host_motor_async_port *)context;
    int ret;

    if (cancelled_count == NULL || !async_cancel_reason_is_valid(reason) ||
        !async_cancel_filter_is_valid(filter)) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    *cancelled_count = 0U;
    if (!async_port_is_ready(port)) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    ret = async_lock(port, (TickType_t)0U);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (!async_port_is_ready(port)) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (port->executing) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    if (port->pending_cancel_valid) {
        ret = async_apply_pending_cancel_locked(port);
        if (ret != HOST_MOTOR_PORT_OK) {
            async_unlock(port);
            return ret;
        }
    }

    ret = async_cancel_queued_jobs_locked(
        port, reason, filter, cancelled_count);
    async_unlock(port);
    return ret;
}

static int async_has_pending_safety(void *context, bool *pending)
{
    struct host_motor_async_port *port =
        (struct host_motor_async_port *)context;

    if (pending == NULL || !async_port_is_ready(port)) {
        if (pending != NULL) {
            *pending = false;
        }
        return pending == NULL ? HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT
                               : HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    *pending = uxQueueMessagesWaiting(port->safety_queue) > 0U;
    return HOST_MOTOR_PORT_OK;
}

static const struct host_motor_job_port_ops async_port_ops = {
    .submit = async_submit_normal,
    .submit_safety = async_submit_safety,
    .pop_completion = async_pop_completion,
    .cancel_pending = async_cancel_pending,
    .has_pending_safety = async_has_pending_safety
};

int host_motor_async_port_init(
    struct host_motor_async_port *port,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT])
{
    int ret;

    if (port == NULL || axes == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (port->initialized) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    ret = host_motor_worker_init(&port->worker, axes);
    if (ret != HOST_MOTOR_WORKER_OK) {
        memset(port, 0, sizeof(*port));
        return map_worker_result(ret);
    }

    port->mutex = xSemaphoreCreateMutex();
    if (port->mutex == NULL) {
        (void)host_motor_worker_deinit(&port->worker);
        memset(port, 0, sizeof(*port));
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    port->normal_queue = xQueueCreate(
        (UBaseType_t)HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY,
        (UBaseType_t)sizeof(struct host_motor_job));
    port->safety_queue = xQueueCreate(
        (UBaseType_t)HOST_MOTOR_ASYNC_SAFETY_QUEUE_CAPACITY,
        (UBaseType_t)sizeof(struct host_motor_job));
    port->completion_queue = xQueueCreate(
        (UBaseType_t)HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY,
        (UBaseType_t)sizeof(struct host_motor_completion));

    if (port->normal_queue == NULL || port->safety_queue == NULL ||
        port->completion_queue == NULL) {
        if (port->normal_queue != NULL) {
            vQueueDelete(port->normal_queue);
        }
        if (port->safety_queue != NULL) {
            vQueueDelete(port->safety_queue);
        }
        if (port->completion_queue != NULL) {
            vQueueDelete(port->completion_queue);
        }
        vSemaphoreDelete(port->mutex);
        (void)host_motor_worker_deinit(&port->worker);
        memset(port, 0, sizeof(*port));
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    memcpy(port->axes, axes, sizeof(port->axes));
    host_motor_completion_init(&port->pending_completion);
    port->port.ops = &async_port_ops;
    port->port.context = port;
    port->last_error = HOST_MOTOR_PORT_OK;
    port->initialized = true;
    return HOST_MOTOR_PORT_OK;
}

int host_motor_async_port_deinit(struct host_motor_async_port *port)
{
    int ret;

    if (port == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (!port->initialized || port->mutex == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    ret = async_lock(port, (TickType_t)0U);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (!async_port_is_ready(port)) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (port->executing ||
        uxQueueMessagesWaiting(port->normal_queue) != 0U ||
        uxQueueMessagesWaiting(port->safety_queue) != 0U ||
        uxQueueMessagesWaiting(port->completion_queue) != 0U ||
        port->pending_completion_valid ||
        port->pending_cancel_valid) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    ret = host_motor_worker_deinit(&port->worker);
    if (ret != HOST_MOTOR_WORKER_OK) {
        async_unlock(port);
        return map_worker_result(ret);
    }

    /* No caller may enter the port after this point.  Mark it unavailable
     * before deleting the queues and mutex so diagnostic readers cannot
     * observe a half-destroyed ready port. */
    port->initialized = false;
    vQueueDelete(port->normal_queue);
    vQueueDelete(port->safety_queue);
    vQueueDelete(port->completion_queue);
    vSemaphoreDelete(port->mutex);
    memset(port, 0, sizeof(*port));
    return HOST_MOTOR_PORT_OK;
}

int host_motor_async_port_process_one(struct host_motor_async_port *port)
{
    struct host_motor_job job;
    struct host_motor_completion completion;
    bool safety;
    int ret;
    int publish_ret;

    if (!async_port_is_ready(port)) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }

    ret = async_lock(port, (TickType_t)0U);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (!async_port_is_ready(port)) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (port->executing) {
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    ret = flush_pending_completion(port);
    if (ret != HOST_MOTOR_PORT_OK) {
        port->last_error = ret;
        async_unlock(port);
        return ret;
    }

    /* 当前事务结束后，安全停止要求的延迟取消必须先于任何下一笔
     * Job 应用。否则普通运动可能在 STOP/STOP_ALL 后继续执行。 */
    ret = async_apply_pending_cancel_locked(port);
    if (ret != HOST_MOTOR_PORT_OK) {
        port->last_error = ret;
        async_unlock(port);
        return ret;
    }

    safety = xQueueReceive(port->safety_queue, &job, (TickType_t)0U) ==
             pdPASS;
    if (!safety && xQueueReceive(port->normal_queue,
                                &job,
                                (TickType_t)0U) != pdPASS) {
        port->last_error = HOST_MOTOR_PORT_ERR_EMPTY;
        async_unlock(port);
        return HOST_MOTOR_PORT_ERR_EMPTY;
    }

    port->executing = true;
    async_unlock(port);

    /* The mutex is deliberately not held across the synchronous motor/Modbus
     * transaction.  The executing flag prevents a second worker invocation,
     * while submit/pop/deinit remain protected by the short critical sections. */
    ret = safety ? host_motor_worker_submit_safety(&port->worker, &job)
                 : host_motor_worker_submit(&port->worker, &job);
    if (ret == HOST_MOTOR_WORKER_OK) {
        ret = host_motor_worker_process_one(&port->worker);
    }

    if (ret == HOST_MOTOR_WORKER_OK) {
        ret = host_motor_worker_pop_completion(&port->worker, &completion);
        if (ret != HOST_MOTOR_WORKER_OK) {
            make_infrastructure_completion(&job, &completion);
            ret = HOST_MOTOR_PORT_ERR_EXECUTION;
        } else {
            ret = HOST_MOTOR_PORT_OK;
        }
    } else {
        /* 即使内部 Worker 出现调度错误，也把已从跨任务队列取出的 Job
         * 转换成可见 Completion，避免上层永久等待。不会重放电机事务。 */
        make_infrastructure_completion(&job, &completion);
        ret = map_worker_result(ret);
    }

    /* A valid port caller cannot hold this mutex for the duration of a motor
     * transaction, so waiting here is bounded by the short queue critical
     * section rather than by Modbus latency. */
    if (async_lock(port, portMAX_DELAY) != HOST_MOTOR_PORT_OK) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    port->executing = false;
    publish_ret = publish_completion(port, &completion);
    if (publish_ret != HOST_MOTOR_PORT_OK) {
        port->last_error = publish_ret;
        async_unlock(port);
        return publish_ret;
    }

    port->last_error = ret;
    async_unlock(port);
    return ret;
}

bool host_motor_async_port_is_initialized(
    const struct host_motor_async_port *port)
{
    return async_port_is_ready(port);
}