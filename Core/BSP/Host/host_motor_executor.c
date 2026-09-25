#include "host_motor_executor.h"

#include <string.h>

static int executor_check_ready(struct host_motor_executor *executor)
{
    if (executor == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }
    if (!executor->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED;
    }
    if (!executor->bound || executor->worker == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND;
    }
    if (!executor->worker->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_WORKER_NOT_INITIALIZED;
    }
    return HOST_MOTOR_EXECUTOR_OK;
}

int host_motor_executor_init(struct host_motor_executor *executor)
{
    if (executor == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }
    if (executor->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_ALREADY_INITIALIZED;
    }

    executor->initialized = true;
    executor->bound = false;
    executor->worker = NULL;
    return HOST_MOTOR_EXECUTOR_OK;
}

int host_motor_executor_bind(
    struct host_motor_executor *executor,
    struct host_motor_worker *worker)
{
    if (executor == NULL || worker == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }
    if (!executor->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED;
    }
    if (executor->bound) {
        return HOST_MOTOR_EXECUTOR_ERR_ALREADY_BOUND;
    }
    if (!worker->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_WORKER_NOT_INITIALIZED;
    }

    executor->worker = worker;
    executor->bound = true;
    return HOST_MOTOR_EXECUTOR_OK;
}

int host_motor_executor_unbind(struct host_motor_executor *executor)
{
    int result;

    if (executor == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }
    if (!executor->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED;
    }
    if (!executor->bound || executor->worker == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND;
    }
    if (!executor->worker->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_WORKER_NOT_INITIALIZED;
    }
    if (!host_motor_worker_is_idle(executor->worker)) {
        return HOST_MOTOR_EXECUTOR_ERR_BUSY;
    }

    executor->worker = NULL;
    executor->bound = false;
    result = HOST_MOTOR_EXECUTOR_OK;
    return result;
}

int host_motor_executor_deinit(struct host_motor_executor *executor)
{
    if (executor == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }
    if (!executor->initialized) {
        return HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED;
    }
    if (executor->bound) {
        return HOST_MOTOR_EXECUTOR_ERR_BUSY;
    }

    memset(executor, 0, sizeof(*executor));
    return HOST_MOTOR_EXECUTOR_OK;
}

int host_motor_executor_submit(
    struct host_motor_executor *executor,
    const struct host_motor_job *job)
{
    int result;

    if (executor == NULL || job == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }

    result = executor_check_ready(executor);
    if (result != HOST_MOTOR_EXECUTOR_OK) {
        return result;
    }

    if (host_motor_job_operation_is_safety(job->operation)) {
        return host_motor_worker_submit_safety(executor->worker, job);
    }
    return host_motor_worker_submit(executor->worker, job);
}

int host_motor_executor_poll(struct host_motor_executor *executor)
{
    int result = executor_check_ready(executor);

    if (result != HOST_MOTOR_EXECUTOR_OK) {
        return result;
    }
    return host_motor_worker_process_one(executor->worker);
}

int host_motor_executor_pop_completion(
    struct host_motor_executor *executor,
    struct host_motor_completion *completion)
{
    int result;

    if (completion == NULL) {
        return HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT;
    }

    result = executor_check_ready(executor);
    if (result != HOST_MOTOR_EXECUTOR_OK) {
        return result;
    }
    return host_motor_worker_pop_completion(executor->worker, completion);
}
