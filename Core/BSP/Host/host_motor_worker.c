#include "host_motor_worker.h"

#include <string.h>

static bool worker_is_ready(const struct host_motor_worker *worker)
{
    return worker != NULL && worker->initialized;
}

static int worker_result(struct host_motor_worker *worker, int result)
{
    if (worker != NULL) {
        worker->last_error = result;
    }
    return result;
}

static size_t next_index(size_t index, size_t capacity)
{
    ++index;
    return index == capacity ? 0U : index;
}

static void copy_axes(
    struct host_motor_worker *worker,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT])
{
    size_t index;

    for (index = 0U; index < HOST_MOTOR_JOB_AXIS_COUNT; ++index) {
        worker->axes[index] = axes[index];
    }
}

static bool operation_is_queueable(const struct host_motor_job *job)
{
    return job != NULL && job->valid &&
           host_motor_job_operation_requires_motor(job->operation);
}

static bool normal_completion_has_room(const struct host_motor_worker *worker)
{
    return worker->normal_completion_count <
           HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY;
}

static bool safety_completion_has_room(const struct host_motor_worker *worker)
{
    return worker->safety_completion_count <
           HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY;
}

static int push_normal_completion(
    struct host_motor_worker *worker,
    const struct host_motor_completion *completion)
{
    if (!normal_completion_has_room(worker)) {
        return HOST_MOTOR_WORKER_ERR_COMPLETION_FULL;
    }

    worker->normal_completions[worker->normal_completion_tail] = *completion;
    worker->normal_completion_tail = next_index(
        worker->normal_completion_tail,
        HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);
    ++worker->normal_completion_count;
    return HOST_MOTOR_WORKER_OK;
}

static int push_safety_completion(
    struct host_motor_worker *worker,
    const struct host_motor_completion *completion)
{
    if (!safety_completion_has_room(worker)) {
        return HOST_MOTOR_WORKER_ERR_COMPLETION_FULL;
    }

    worker->safety_completions[worker->safety_completion_tail] = *completion;
    worker->safety_completion_tail = next_index(
        worker->safety_completion_tail,
        HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY);
    ++worker->safety_completion_count;
    return HOST_MOTOR_WORKER_OK;
}

static int push_completion(
    struct host_motor_worker *worker,
    const struct host_motor_completion *completion,
    bool safety)
{
    return safety ? push_safety_completion(worker, completion)
                  : push_normal_completion(worker, completion);
}

static int submit_to_queue(
    struct host_motor_job *queue,
    size_t capacity,
    size_t *head,
    size_t *tail,
    size_t *count,
    const struct host_motor_job *job)
{
    if (*count >= capacity) {
        return HOST_MOTOR_WORKER_ERR_QUEUE_FULL;
    }

    queue[*tail] = *job;
    *tail = next_index(*tail, capacity);
    ++*count;
    (void)head;
    return HOST_MOTOR_WORKER_OK;
}

static int pop_from_queue(
    struct host_motor_job *queue,
    size_t capacity,
    size_t *head,
    size_t *count,
    struct host_motor_job *job)
{
    if (*count == 0U) {
        return HOST_MOTOR_WORKER_ERR_EMPTY;
    }

    *job = queue[*head];
    *head = next_index(*head, capacity);
    --*count;
    return HOST_MOTOR_WORKER_OK;
}

static void begin_cancelled_completion(
    struct host_motor_completion *completion,
    const struct host_motor_job *job)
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

static bool job_is_motion(const struct host_motor_job *job)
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

static bool cancel_filter_is_valid(
    const struct host_motor_worker_cancel_filter *filter)
{
    return filter != NULL &&
           (!filter->match_axis ||
            (filter->axis <= HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT));
}

static bool job_matches_cancel_filter(
    const struct host_motor_job *job,
    const struct host_motor_worker_cancel_filter *filter)
{
    if (job == NULL || filter == NULL) {
        return false;
    }
    if (filter->match_axis && job->axis != filter->axis) {
        return false;
    }
    if (filter->motion_only && !job_is_motion(job)) {
        return false;
    }
    return true;
}

static size_t count_matching_normal_jobs(
    const struct host_motor_worker *worker,
    const struct host_motor_worker_cancel_filter *filter)
{
    size_t count = 0U;
    size_t index = worker->normal_head;
    size_t scanned;

    for (scanned = 0U; scanned < worker->normal_count; ++scanned) {
        if (job_matches_cancel_filter(&worker->normal_jobs[index], filter)) {
            ++count;
        }
        index = next_index(index, HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);
    }
    return count;
}

int host_motor_worker_init(
    struct host_motor_worker *worker,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT])
{
    if (worker == NULL || axes == NULL) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    }
    if (worker->initialized) {
        /* 不允许重复 init 覆盖活动队列、在途任务或未消费结果。 */
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_BUSY);
    }

    memset(worker, 0, sizeof(*worker));
    copy_axes(worker, axes);
    worker->last_error = HOST_MOTOR_WORKER_OK;
    worker->initialized = true;
    return HOST_MOTOR_WORKER_OK;
}

int host_motor_worker_deinit(struct host_motor_worker *worker)
{
    if (worker == NULL) {
        return HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT;
    }
    if (!worker->initialized) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    }
    if (worker->executing || worker->normal_count != 0U ||
        worker->safety_count != 0U ||
        worker->normal_completion_count != 0U ||
        worker->safety_completion_count != 0U) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_BUSY);
    }

    memset(worker, 0, sizeof(*worker));
    return HOST_MOTOR_WORKER_OK;
}

int host_motor_worker_submit(
    struct host_motor_worker *worker,
    const struct host_motor_job *job)
{
    int ret;

    if (worker == NULL) {
        return HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT;
    }
    if (!worker->initialized) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    }
    if (job == NULL) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    }
    if (!operation_is_queueable(job) ||
        host_motor_job_operation_is_safety(job->operation)) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_INVALID_JOB);
    }
    /* 为每个已入队 Job 预留一个普通 Completion 槽，确保后续取消可回报。 */
    if (worker->normal_count + worker->normal_completion_count >=
        HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_QUEUE_FULL);
    }

    ret = submit_to_queue(worker->normal_jobs,
                          HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY,
                          &worker->normal_head,
                          &worker->normal_tail,
                          &worker->normal_count,
                          job);
    return worker_result(worker, ret);
}

int host_motor_worker_submit_safety(
    struct host_motor_worker *worker,
    const struct host_motor_job *job)
{
    int ret;

    if (worker == NULL) {
        return HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT;
    }
    if (!worker->initialized) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    }
    if (job == NULL) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    }
    if (!operation_is_queueable(job) ||
        !host_motor_job_operation_is_safety(job->operation)) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_INVALID_JOB);
    }
    /* 安全 Completion 有独立容量，不会被普通响应占满。 */
    if (worker->safety_count + worker->safety_completion_count >=
        HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_QUEUE_FULL);
    }

    ret = submit_to_queue(worker->safety_jobs,
                          HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY,
                          &worker->safety_head,
                          &worker->safety_tail,
                          &worker->safety_count,
                          job);
    return worker_result(worker, ret);
}

int host_motor_worker_process_one(struct host_motor_worker *worker)
{
    struct host_motor_job job;
    struct host_motor_completion completion;
    bool safety;
    int ret;
    int execute_result;

    if (worker == NULL) {
        return HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT;
    }
    if (!worker->initialized) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    }
    if (worker->executing) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_BUSY);
    }
    if (worker->safety_count == 0U && worker->normal_count == 0U) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_EMPTY);
    }

    safety = worker->safety_count != 0U;
    if (safety) {
        if (!safety_completion_has_room(worker)) {
            return worker_result(worker,
                                 HOST_MOTOR_WORKER_ERR_COMPLETION_FULL);
        }
        ret = pop_from_queue(worker->safety_jobs,
                             HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY,
                             &worker->safety_head,
                             &worker->safety_count,
                             &job);
    } else {
        if (!normal_completion_has_room(worker)) {
            return worker_result(worker,
                                 HOST_MOTOR_WORKER_ERR_COMPLETION_FULL);
        }
        ret = pop_from_queue(worker->normal_jobs,
                             HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY,
                             &worker->normal_head,
                             &worker->normal_count,
                             &job);
    }
    if (ret != HOST_MOTOR_WORKER_OK) {
        return worker_result(worker, ret);
    }

    worker->executing = true;
    execute_result = host_motor_job_execute_with_controls(&job, worker->axes, worker->dc, worker->vehicle,
        worker->now_ms, &completion);
    worker->executing = false;
    if (!completion.valid) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_EXECUTION);
    }

    ret = push_completion(worker, &completion, safety);
    if (ret != HOST_MOTOR_WORKER_OK) {
        return worker_result(worker, ret);
    }

    /* 电机错误属于 Completion 业务结果，不是 Worker 队列错误。 */
    (void)execute_result;
    return worker_result(worker, HOST_MOTOR_WORKER_OK);
}

int host_motor_worker_cancel_pending_filtered(
    struct host_motor_worker *worker,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    size_t cancelled = 0U;
    size_t matching_count;
    size_t original_count;
    size_t scanned;

    if (cancelled_count != NULL) {
        *cancelled_count = 0U;
    }
    if (worker == NULL || cancelled_count == NULL) {
        return HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT;
    }
    if (!worker->initialized) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    }
    if (!cancel_reason_is_valid(reason) ||
        !cancel_filter_is_valid(filter)) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    }

    matching_count = count_matching_normal_jobs(worker, filter);
    if (matching_count >
        HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY -
            worker->normal_completion_count) {
        /* 预检失败时不修改队列，调用者可以稍后重试。 */
        return worker_result(worker,
                             HOST_MOTOR_WORKER_ERR_COMPLETION_FULL);
    }

    original_count = worker->normal_count;
    for (scanned = 0U; scanned < original_count; ++scanned) {
        struct host_motor_job job;
        struct host_motor_completion completion;
        int ret;

        ret = pop_from_queue(worker->normal_jobs,
                             HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY,
                             &worker->normal_head,
                             &worker->normal_count,
                             &job);
        if (ret != HOST_MOTOR_WORKER_OK) {
            *cancelled_count = cancelled;
            return worker_result(worker, ret);
        }

        if (!job_matches_cancel_filter(&job, filter)) {
            ret = submit_to_queue(worker->normal_jobs,
                                  HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY,
                                  &worker->normal_head,
                                  &worker->normal_tail,
                                  &worker->normal_count,
                                  &job);
            if (ret != HOST_MOTOR_WORKER_OK) {
                *cancelled_count = cancelled;
                return worker_result(worker, ret);
            }
            continue;
        }

        begin_cancelled_completion(&completion, &job);
        host_motor_completion_mark_cancelled(&completion, reason);
        if (!completion.cancelled) {
            *cancelled_count = cancelled;
            return worker_result(worker,
                                 HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
        }

        ret = push_normal_completion(worker, &completion);
        if (ret != HOST_MOTOR_WORKER_OK) {
            *cancelled_count = cancelled;
            return worker_result(worker, ret);
        }
        ++cancelled;
    }

    *cancelled_count = cancelled;
    return worker_result(worker, HOST_MOTOR_WORKER_OK);
}

int host_motor_worker_cancel_pending(
    struct host_motor_worker *worker,
    enum host_motor_job_cancel_reason reason,
    size_t *cancelled_count)
{
    const struct host_motor_worker_cancel_filter filter = {
        .match_axis = false,
        .axis = 0U,
        .motion_only = false
    };

    return host_motor_worker_cancel_pending_filtered(
        worker, reason, &filter, cancelled_count);
}

int host_motor_worker_pop_completion(
    struct host_motor_worker *worker,
    struct host_motor_completion *completion)
{
    if (worker == NULL || completion == NULL) {
        return HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT;
    }
    if (!worker->initialized) {
        return worker_result(worker, HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    }
    if (worker->safety_completion_count != 0U) {
        *completion = worker->safety_completions[
            worker->safety_completion_head];
        worker->safety_completion_head = next_index(
            worker->safety_completion_head,
            HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY);
        --worker->safety_completion_count;
        return worker_result(worker, HOST_MOTOR_WORKER_OK);
    }
    if (worker->normal_completion_count != 0U) {
        *completion = worker->normal_completions[
            worker->normal_completion_head];
        worker->normal_completion_head = next_index(
            worker->normal_completion_head,
            HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);
        --worker->normal_completion_count;
        return worker_result(worker, HOST_MOTOR_WORKER_OK);
    }
    return worker_result(worker, HOST_MOTOR_WORKER_ERR_EMPTY);
}

bool host_motor_worker_is_idle(const struct host_motor_worker *worker)
{
    return worker_is_ready(worker) && !worker->executing &&
           worker->normal_count == 0U && worker->safety_count == 0U &&
           worker->normal_completion_count == 0U &&
           worker->safety_completion_count == 0U;
}

size_t host_motor_worker_pending_normal(
    const struct host_motor_worker *worker)
{
    return worker_is_ready(worker) ? worker->normal_count : 0U;
}

size_t host_motor_worker_pending_safety(
    const struct host_motor_worker *worker)
{
    return worker_is_ready(worker) ? worker->safety_count : 0U;
}

size_t host_motor_worker_pending_completions(
    const struct host_motor_worker *worker)
{
    return worker_is_ready(worker)
               ? worker->normal_completion_count +
                     worker->safety_completion_count
               : 0U;
}