#include "host_motor_port.h"

#include <string.h>

static int sync_submit(void *context, const struct host_motor_job *job);
static int sync_submit_safety(void *context, const struct host_motor_job *job);
static int sync_pop_completion(
    void *context, struct host_motor_completion *completion);
static int sync_cancel_pending(
    void *context,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count);

static const struct host_motor_job_port_ops sync_port_ops = {
    .submit = sync_submit,
    .submit_safety = sync_submit_safety,
    .pop_completion = sync_pop_completion,
    .cancel_pending = sync_cancel_pending
};

static int validate_port(const struct host_motor_job_port *port)
{
    if (port == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    /*
     * context is an opaque implementation detail and may legitimately be
     * NULL for a stateless adapter (for example, a test/fault-injection
     * port). Implementations that need context validate it themselves.
     */
    if (port->ops == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_BOUND;
    }
    return HOST_MOTOR_PORT_OK;
}

static int validate_sync_port(const struct host_motor_sync_port *sync_port)
{
    const struct host_motor_executor *executor;

    if (sync_port == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (!sync_port->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    executor = sync_port->executor;
    if (executor == NULL || !executor->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (!executor->bound || executor->worker == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_BOUND;
    }
    if (!executor->worker->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    return HOST_MOTOR_PORT_OK;
}

static bool cancel_reason_is_valid(enum host_motor_job_cancel_reason reason)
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

static bool cancel_filter_is_valid(
    const struct host_motor_worker_cancel_filter *filter)
{
    return filter != NULL &&
           (!filter->match_axis ||
            (filter->axis >= 1U &&
             filter->axis <= HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT));
}

static int map_worker_result(int result)
{
    switch (result) {
    case HOST_MOTOR_WORKER_OK:
        return HOST_MOTOR_PORT_OK;
    case HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT:
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    case HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED:
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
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
    case HOST_MOTOR_WORKER_ERR_EXECUTION:
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    default:
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    }
}

static int map_executor_result(int result)
{
    switch (result) {
    case HOST_MOTOR_EXECUTOR_OK:
        return HOST_MOTOR_PORT_OK;
    case HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT:
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    case HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED:
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    case HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND:
        return HOST_MOTOR_PORT_ERR_NOT_BOUND;
    case HOST_MOTOR_EXECUTOR_ERR_WORKER_NOT_INITIALIZED:
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    case HOST_MOTOR_EXECUTOR_ERR_BUSY:
        return HOST_MOTOR_PORT_ERR_BUSY;
    case HOST_MOTOR_EXECUTOR_ERR_ALREADY_INITIALIZED:
    case HOST_MOTOR_EXECUTOR_ERR_ALREADY_BOUND:
    default:
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    }
}

static bool job_is_valid_for_path(
    const struct host_motor_job *job, bool safety_path)
{
    if (job == NULL || !job->valid ||
        !host_motor_job_operation_requires_motor(job->operation)) {
        return false;
    }
    return host_motor_job_operation_is_safety(job->operation) == safety_path;
}

static int sync_submit_common(
    struct host_motor_sync_port *sync_port,
    const struct host_motor_job *job,
    bool safety_path)
{
    struct host_motor_completion completion;
    int ret;

    ret = validate_sync_port(sync_port);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (!job_is_valid_for_path(job, safety_path)) {
        return HOST_MOTOR_PORT_ERR_INVALID_JOB;
    }
    if (sync_port->executing) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }
    if (sync_port->completion_pending) {
        /* 不覆盖上一个尚未消费的执行结果。 */
        return HOST_MOTOR_PORT_ERR_COMPLETION_FULL;
    }
    if (!host_motor_worker_is_idle(sync_port->executor->worker)) {
        /* 同步端口必须独占 Executor/Worker，不能吞并他方任务或结果。 */
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    sync_port->executing = true;
    ret = host_motor_executor_submit(sync_port->executor, job);
    if (ret != HOST_MOTOR_WORKER_OK) {
        sync_port->executing = false;
        return map_worker_result(ret);
    }

    /* 当前阶段在调用上下文中立即执行；以后可替换为真正异步入队。 */
    ret = host_motor_executor_poll(sync_port->executor);
    if (ret != HOST_MOTOR_EXECUTOR_OK) {
        sync_port->executing = false;
        return map_executor_result(ret);
    }

    ret = host_motor_executor_pop_completion(
        sync_port->executor, &completion);
    if (ret != HOST_MOTOR_EXECUTOR_OK) {
        sync_port->executing = false;
        return map_executor_result(ret);
    }
    if (!completion.valid) {
        sync_port->executing = false;
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    }

    sync_port->completion = completion;
    sync_port->completion_pending = true;
    sync_port->executing = false;
    return HOST_MOTOR_PORT_OK;
}

static int sync_submit(void *context, const struct host_motor_job *job)
{
    return sync_submit_common(
        (struct host_motor_sync_port *)context, job, false);
}

static int sync_submit_safety(void *context, const struct host_motor_job *job)
{
    return sync_submit_common(
        (struct host_motor_sync_port *)context, job, true);
}

static int sync_pop_completion(
    void *context, struct host_motor_completion *completion)
{
    struct host_motor_sync_port *sync_port =
        (struct host_motor_sync_port *)context;
    int ret;

    if (completion == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    ret = validate_sync_port(sync_port);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (sync_port->executing) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }
    if (!sync_port->completion_pending) {
        return HOST_MOTOR_PORT_ERR_EMPTY;
    }

    *completion = sync_port->completion;
    memset(&sync_port->completion, 0, sizeof(sync_port->completion));
    sync_port->completion_pending = false;
    return HOST_MOTOR_PORT_OK;
}

static int sync_cancel_pending(
    void *context,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    struct host_motor_sync_port *sync_port =
        (struct host_motor_sync_port *)context;
    int ret;

    if (cancelled_count != NULL) {
        *cancelled_count = 0U;
    }
    if (cancelled_count == NULL || !cancel_reason_is_valid(reason) ||
        !cancel_filter_is_valid(filter)) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }

    ret = validate_sync_port(sync_port);
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }
    if (sync_port->executing ||
        !host_motor_worker_is_idle(sync_port->executor->worker)) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    /* submit 是同步的：返回时 Job 已执行，不存在可取消的排队任务。 */
    return HOST_MOTOR_PORT_OK;
}

int host_motor_job_port_submit(
    struct host_motor_job_port *port,
    const struct host_motor_job *job)
{
    int ret = validate_port(port);

    if (ret != HOST_MOTOR_PORT_OK || job == NULL) {
        return job == NULL ? HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT : ret;
    }
    if (port->ops->submit == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
    }
    return port->ops->submit(port->context, job);
}

int host_motor_job_port_submit_safety(
    struct host_motor_job_port *port,
    const struct host_motor_job *job)
{
    int ret = validate_port(port);

    if (ret != HOST_MOTOR_PORT_OK || job == NULL) {
        return job == NULL ? HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT : ret;
    }
    if (port->ops->submit_safety == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
    }
    return port->ops->submit_safety(port->context, job);
}

int host_motor_job_port_pop_completion(
    struct host_motor_job_port *port,
    struct host_motor_completion *completion)
{
    int ret = validate_port(port);

    if (ret != HOST_MOTOR_PORT_OK || completion == NULL) {
        return completion == NULL ? HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT : ret;
    }
    if (port->ops->pop_completion == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
    }
    return port->ops->pop_completion(port->context, completion);
}

int host_motor_job_port_cancel_pending(
    struct host_motor_job_port *port,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    int ret;

    if (cancelled_count != NULL) {
        *cancelled_count = 0U;
    }
    ret = validate_port(port);
    if (ret != HOST_MOTOR_PORT_OK || cancelled_count == NULL) {
        return cancelled_count == NULL
                   ? HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT
                   : ret;
    }
    if (port->ops->cancel_pending == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
    }
    return port->ops->cancel_pending(
        port->context, reason, filter, cancelled_count);
}

int host_motor_job_port_has_pending_safety(
    struct host_motor_job_port *port,
    bool *pending)
{
    int ret;

    if (pending != NULL) {
        *pending = false;
    }
    ret = validate_port(port);
    if (ret != HOST_MOTOR_PORT_OK || pending == NULL) {
        return pending == NULL
                   ? HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT
                   : ret;
    }
    if (port->ops->has_pending_safety == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
    }
    return port->ops->has_pending_safety(port->context, pending);
}

int host_motor_sync_port_init(
    struct host_motor_sync_port *sync_port,
    struct host_motor_job_port *port,
    struct host_motor_executor *executor)
{
    if (sync_port == NULL || port == NULL || executor == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (sync_port->initialized) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }
    if (port->ops != NULL || port->context != NULL) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }
    if (!executor->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (!executor->bound || executor->worker == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_BOUND;
    }
    if (!executor->worker->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (!host_motor_worker_is_idle(executor->worker)) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    memset(sync_port, 0, sizeof(*sync_port));
    sync_port->executor = executor;
    sync_port->initialized = true;
    port->ops = &sync_port_ops;
    port->context = sync_port;
    return HOST_MOTOR_PORT_OK;
}

int host_motor_sync_port_deinit(
    struct host_motor_sync_port *sync_port,
    struct host_motor_job_port *port)
{
    struct host_motor_executor *executor;

    if (sync_port == NULL || port == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (!sync_port->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (port->ops != &sync_port_ops || port->context != sync_port) {
        return HOST_MOTOR_PORT_ERR_NOT_BOUND;
    }
    if (sync_port->executing || sync_port->completion_pending) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    executor = sync_port->executor;
    if (executor == NULL || !executor->initialized) {
        return HOST_MOTOR_PORT_ERR_NOT_INITIALIZED;
    }
    if (!executor->bound || executor->worker == NULL) {
        return HOST_MOTOR_PORT_ERR_NOT_BOUND;
    }
    if (!host_motor_worker_is_idle(executor->worker)) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    memset(port, 0, sizeof(*port));
    memset(sync_port, 0, sizeof(*sync_port));
    return HOST_MOTOR_PORT_OK;
}
