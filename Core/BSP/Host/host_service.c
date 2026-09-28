/**
 * @file    host_service.c
 * @brief   USART1 主机协议的任务级业务编排。
 */
#include "host_service.h"
#include "host_status_reporter.h"

#include <string.h>

static bool time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void reset_watchdog_stop_results(struct host_service *service)
{
    uint8_t axis;

    if (service == NULL) {
        return;
    }

    service->watchdog_stop_attempted = false;
    service->watchdog_stop_retry_mask = 0U;
    service->watchdog_stop_retry_after_ms = 0U;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        service->watchdog_stop_attempts[axis] = 0U;
        service->watchdog_stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
    }
}

static bool command_is_safety(uint8_t command)
{
    return command == HOST_PROTOCOL_CMD_STOP ||
           command == HOST_PROTOCOL_CMD_STOP_ALL ||
           command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG;
}

static void remember_error(struct host_service *service, int error)
{
    if (service != NULL && error != HOST_SERVICE_OK &&
        error != HOST_SERVICE_STATUS_DROPPED) {
        service->last_error = error;
    }
}

static int enqueue_response(struct host_service *service,
                            const struct host_protocol_frame *response)
{
    enum host_transport_tx_priority priority;
    int ret;

    if (service == NULL || response == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    /* 旧响应必须先入 TX；不能让新响应越过 pending FIFO。 */
    if (service->pending_response_count != 0U) {
        if (service->pending_response_count >=
            HOST_SERVICE_PENDING_RESPONSE_CAPACITY) {
            return HOST_SERVICE_ERR_RESPONSE_FULL;
        }
        service->pending_responses[service->pending_response_tail] = *response;
        service->pending_response_tail =
            (service->pending_response_tail + 1U) %
            HOST_SERVICE_PENDING_RESPONSE_CAPACITY;
        ++service->pending_response_count;
        return HOST_SERVICE_OK;
    }

    priority = command_is_safety(response->command)
                   ? HOST_TRANSPORT_TX_PRIORITY_SAFETY
                   : HOST_TRANSPORT_TX_PRIORITY_RESPONSE;
    ret = host_transport_enqueue_tx_frame(&service->transport, response,
                                          priority);
    if (ret != HOST_TRANSPORT_ERR_TX_QUEUE_FULL) {
        return ret;
    }

    if (service->pending_response_count >=
        HOST_SERVICE_PENDING_RESPONSE_CAPACITY) {
        return HOST_SERVICE_ERR_RESPONSE_FULL;
    }
    service->pending_responses[service->pending_response_tail] = *response;
    service->pending_response_tail =
        (service->pending_response_tail + 1U) %
        HOST_SERVICE_PENDING_RESPONSE_CAPACITY;
    ++service->pending_response_count;
    return HOST_SERVICE_OK;
}

static int flush_pending_responses(struct host_service *service)
{
    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    while (service->pending_response_count != 0U) {
        const struct host_protocol_frame *response =
            &service->pending_responses[service->pending_response_head];
        enum host_transport_tx_priority priority =
            command_is_safety(response->command)
                ? HOST_TRANSPORT_TX_PRIORITY_SAFETY
                : HOST_TRANSPORT_TX_PRIORITY_RESPONSE;
        int ret = host_transport_enqueue_tx_frame(&service->transport,
                                                  response, priority);

        if (ret == HOST_TRANSPORT_ERR_TX_QUEUE_FULL) {
            return HOST_SERVICE_OK;
        }
        if (ret != HOST_TRANSPORT_OK) {
            return ret;
        }

        service->pending_response_head =
            (service->pending_response_head + 1U) %
            HOST_SERVICE_PENDING_RESPONSE_CAPACITY;
        --service->pending_response_count;
    }
    return HOST_SERVICE_OK;
}

static int response_capacity_available(const struct host_service *service,
                                       bool *available)
{
    struct host_transport_queue_status status;
    size_t occupied;
    const size_t capacity = HOST_TRANSPORT_TX_PRIORITY_CAPACITY +
                            HOST_SERVICE_PENDING_RESPONSE_CAPACITY;
    int ret;

    if (service == NULL || available == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    *available = false;
    ret = host_transport_get_queue_status(&service->transport, &status);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }

    occupied = status.tx_priority_count + service->pending_response_count;
    if (service->pending_command_valid) {
        ++occupied;
    }
    if (service->pending_user_safety_valid) {
        ++occupied;
    }
    *available = occupied < capacity;
    return HOST_SERVICE_OK;
}

static bool rx_event_is_no_response_request(
    const struct host_transport_rx_event *event)
{
    const struct host_protocol_frame *frame;

    if (event == NULL) {
        return false;
    }
    frame = &event->frame;
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK &&
           frame->type == HOST_PROTOCOL_TYPE_REQUEST &&
           frame->command == HOST_PROTOCOL_CMD_HEARTBEAT &&
           frame->axis == HOST_DISPATCH_BROADCAST_AXIS &&
           frame->payload_length == 0U;
}

static uint16_t port_error_to_protocol_result(int port_error)
{
    switch (port_error) {
    case HOST_MOTOR_PORT_ERR_BUSY:
    case HOST_MOTOR_PORT_ERR_QUEUE_FULL:
    case HOST_MOTOR_PORT_ERR_COMPLETION_FULL:
        return HOST_PROTOCOL_RESULT_BUSY;
    case HOST_MOTOR_PORT_ERR_NOT_INITIALIZED:
    case HOST_MOTOR_PORT_ERR_NOT_BOUND:
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    case HOST_MOTOR_PORT_ERR_NOT_SUPPORTED:
        return HOST_PROTOCOL_RESULT_NOT_SUPPORTED;
    case HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT:
    case HOST_MOTOR_PORT_ERR_INVALID_JOB:
        return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    case HOST_MOTOR_PORT_ERR_EMPTY:
    case HOST_MOTOR_PORT_ERR_EXECUTION:
    default:
        return HOST_PROTOCOL_RESULT_COMMUNICATION;
    }
}

static int protocol_result_to_motor_result(uint16_t result)
{
    switch (result) {
    case HOST_PROTOCOL_RESULT_OK:
        return MOTOR_OK;
    case HOST_PROTOCOL_RESULT_BUSY:
        return MOTOR_ERR_BUSY;
    case HOST_PROTOCOL_RESULT_NOT_INITIALIZED:
        return MOTOR_ERR_NOT_INITIALIZED;
    case HOST_PROTOCOL_RESULT_NOT_SUPPORTED:
        return MOTOR_ERR_NOT_IMPLEMENTED;
    case HOST_PROTOCOL_RESULT_INVALID_PARAMETER:
        return MOTOR_ERR_INVALID;
    case HOST_PROTOCOL_RESULT_RANGE:
        return MOTOR_ERR_RANGE;
    case HOST_PROTOCOL_RESULT_TIMEOUT:
        return MOTOR_ERR_TIMEOUT;
    default:
        return MOTOR_ERR_IO;
    }
}

static void set_completion_identity_from_job(
    struct host_motor_completion *completion,
    const struct host_motor_job *job)
{
    completion->valid = true;
    completion->response_required = job->response_required;
    completion->source = job->source;
    completion->response_kind = job->response_kind;
    completion->operation = job->operation;
    completion->sequence = job->sequence;
    completion->command = job->command;
    completion->axis = job->axis;
}

static void make_port_error_completion(
    const struct host_motor_job *job,
    int port_error,
    struct host_motor_completion *completion)
{
    uint8_t axis;
    uint16_t protocol_result;

    host_motor_completion_init(completion);
    set_completion_identity_from_job(completion, job);
    protocol_result = port_error_to_protocol_result(port_error);
    completion->protocol_result_valid = true;
    completion->protocol_result = protocol_result;
    completion->motor_result = protocol_result_to_motor_result(protocol_result);

    /* STOP_ALL 响应仍逐轴列出失败，不能把未执行伪装成成功。 */
    if (job->operation == HOST_MOTOR_JOB_STOP_ALL) {
        for (axis = 0U; axis < HOST_MOTOR_JOB_AXIS_COUNT; ++axis) {
            completion->stop_results[axis] = completion->motor_result;
        }
    }
}

static bool completion_matches_job(
    const struct host_motor_completion *completion,
    const struct host_motor_job *job)
{
    return completion != NULL && job != NULL && completion->valid &&
           completion->operation == job->operation &&
           completion->sequence == job->sequence &&
           completion->command == job->command &&
           completion->axis == job->axis &&
           completion->response_required == job->response_required &&
           completion->source == job->source &&
           completion->response_kind == job->response_kind;
}

static void capture_watchdog_snapshot(
    struct host_service *service,
    struct host_motor_completion *completion)
{
    completion->watchdog_state_valid =
        host_watchdog_is_ready(&service->watchdog) ||
        host_watchdog_is_latched(&service->watchdog);
    completion->watchdog_latched =
        host_watchdog_is_latched(&service->watchdog);
}

/*
 * Job Port 只负责提交；Completion 由 drain_completions() 统一消费。
 * 同步端口会在 submit 后立即产生 Completion，因此旧运行时仍能在一次
 * host_service_process() 中得到响应；异步端口则保留 pending Job，等待
 * MotorControlTask 执行完成后再由 HostTask 取回结果。
 */
static int submit_job_through_port(
    struct host_service *service,
    const struct host_motor_job *job,
    struct host_motor_job *pending_job,
    bool *pending_valid)
{
    int ret;

    if (service == NULL || job == NULL || pending_job == NULL ||
        pending_valid == NULL || !job->valid) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (*pending_valid) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

    if (host_motor_job_operation_is_safety(job->operation)) {
        ret = host_motor_job_port_submit_safety(service->job_port, job);
    } else {
        ret = host_motor_job_port_submit(service->job_port, job);
    }
    if (ret != HOST_MOTOR_PORT_OK) {
        return ret;
    }

    *pending_job = *job;
    *pending_valid = true;
    return HOST_MOTOR_PORT_OK;
}

enum pending_job_slot {
    PENDING_JOB_NONE = 0,
    PENDING_JOB_COMMAND,
    PENDING_JOB_USER_SAFETY,
    PENDING_JOB_WATCHDOG,
    PENDING_JOB_STATUS
};

static enum pending_job_slot find_pending_job(
    struct host_service *service,
    const struct host_motor_completion *completion,
    struct host_motor_job **job,
    bool **valid)
{
    uint8_t index;

    if (service == NULL || completion == NULL || job == NULL || valid == NULL) {
        return PENDING_JOB_NONE;
    }

    *job = NULL;
    *valid = NULL;
    if (completion->source == HOST_MOTOR_JOB_SOURCE_STATUS) {
        if (completion->axis < 1U ||
            completion->axis > HOST_DISPATCH_AXIS_COUNT) {
            return PENDING_JOB_NONE;
        }
        index = (uint8_t)(completion->axis - 1U);
        *job = &service->pending_status[index];
        *valid = &service->pending_status_valid[index];
        if (!*valid || !completion_matches_job(completion, *job)) {
            return PENDING_JOB_NONE;
        }
        return PENDING_JOB_STATUS;
    }

    if (completion->source == HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY) {
        *job = &service->pending_watchdog;
        *valid = &service->pending_watchdog_valid;
        if (!*valid || !completion_matches_job(completion, *job)) {
            return PENDING_JOB_NONE;
        }
        return PENDING_JOB_WATCHDOG;
    }

    if (completion->source != HOST_MOTOR_JOB_SOURCE_COMMAND) {
        return PENDING_JOB_NONE;
    }

    if (host_motor_job_operation_is_safety(completion->operation)) {
        *job = &service->pending_user_safety;
        *valid = &service->pending_user_safety_valid;
        if (!*valid || !completion_matches_job(completion, *job)) {
            return PENDING_JOB_NONE;
        }
        return PENDING_JOB_USER_SAFETY;
    }

    *job = &service->pending_command;
    *valid = &service->pending_command_valid;
    if (!*valid || !completion_matches_job(completion, *job)) {
        return PENDING_JOB_NONE;
    }
    return PENDING_JOB_COMMAND;
}

static int complete_command_completion(
    struct host_service *service,
    const struct host_motor_completion *completion,
    struct host_protocol_frame *response,
    bool *has_response)
{
    int ret;

    if (service == NULL || completion == NULL || response == NULL ||
        has_response == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    ret = host_dispatch_complete(completion, response, has_response);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }

    /* CLEAR_WATCHDOG 的状态只在实际完成且结果为 OK 后重置。 */
    if (completion->operation == HOST_MOTOR_JOB_CLEAR_WATCHDOG &&
        completion->protocol_result_valid &&
        completion->protocol_result == HOST_PROTOCOL_RESULT_OK &&
        !host_watchdog_is_latched(&service->watchdog)) {
        ++service->watchdog_generation;
        reset_watchdog_stop_results(service);
    }

    if (*has_response) {
        ret = enqueue_response(service, response);
        if (ret != HOST_SERVICE_OK) {
            return ret;
        }
    }
    return HOST_SERVICE_OK;
}

static int complete_status_completion(
    struct host_service *service,
    struct host_motor_completion *completion)
{
    struct host_protocol_frame response;
    bool has_response = false;
    int ret;

    if (service == NULL || completion == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    ret = host_dispatch_complete(completion, &response, &has_response);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (!has_response ||
        completion->response_kind != HOST_MOTOR_JOB_RESPONSE_STATUS) {
        return HOST_PROTOCOL_ERR_CALLBACK;
    }

    /* type=0x82 状态上报始终使用固定 40 字节状态块。 */
    if (response.payload_length != HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE) {
        struct host_status_reporter_snapshot snapshot = {0};
        uint16_t result;

        if (response.payload_length != sizeof(result)) {
            return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        result = (uint16_t)response.payload[0] |
                 (uint16_t)((uint16_t)response.payload[1] << 8U);
        snapshot.result = result;
        snapshot.watchdog_state_valid = completion->watchdog_state_valid;
        snapshot.watchdog_latched = completion->watchdog_latched;
        ret = host_status_reporter_build_payload(
            &snapshot, response.payload, sizeof(response.payload));
        if (ret != HOST_PROTOCOL_OK) {
            return ret;
        }
        response.payload_length = HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE;
    }

    response.type = HOST_PROTOCOL_TYPE_STATUS;
    response.sequence = service->next_status_sequence++;
    ret = host_transport_enqueue_tx_frame(
        &service->transport, &response, HOST_TRANSPORT_TX_PRIORITY_STATUS);
    if (ret == HOST_TRANSPORT_STATUS_DROPPED) {
        return HOST_SERVICE_STATUS_DROPPED;
    }
    return ret;
}

static int complete_watchdog_completion(
    struct host_service *service,
    const struct host_motor_completion *completion,
    const struct host_motor_job *job,
    uint32_t now_ms)
{
    uint8_t axis;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL || completion == NULL || job == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    /* CLEAR_WATCHDOG 可先于异步 STOP completion 完成。旧代次只回收槽位，
     * 不得覆盖新一轮诊断结果，也不得安排过期的重试。 */
    if (service->pending_watchdog_generation != service->watchdog_generation) {
        return HOST_SERVICE_OK;
    }

    if (job->operation == HOST_MOTOR_JOB_STOP_ALL) {
        for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
            int result = completion->stop_results[axis];
            uint8_t bit = (uint8_t)(1U << axis);

            service->watchdog_stop_results[axis] = result;
            if (service->watchdog_stop_attempts[axis] <
                HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS && result != MOTOR_OK) {
                service->watchdog_stop_retry_mask |= bit;
            } else {
                service->watchdog_stop_retry_mask &= (uint8_t)~bit;
            }
            if (result != MOTOR_OK && first_error == HOST_SERVICE_OK) {
                first_error = result;
            }
        }
    } else if (job->operation == HOST_MOTOR_JOB_STOP &&
               job->axis >= 1U && job->axis <= HOST_DISPATCH_AXIS_COUNT) {
        axis = (uint8_t)(job->axis - 1U);
        service->watchdog_stop_results[axis] = completion->motor_result;
        if (completion->motor_result != MOTOR_OK) {
            first_error = completion->motor_result;
        }
    } else {
        return HOST_SERVICE_ERR_COMPLETION;
    }

    if (completion->protocol_result_valid &&
        completion->protocol_result != HOST_PROTOCOL_RESULT_OK &&
        first_error == HOST_SERVICE_OK) {
        first_error = protocol_result_to_motor_result(
            completion->protocol_result);
    }

    if (service->watchdog_stop_retry_mask != 0U) {
        service->watchdog_stop_retry_after_ms =
            now_ms + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS;
    }

    /* 看门狗保护是内部尽力而为动作：记录每轴失败，但不能让安全
     * 保护的诊断结果阻断后续协议处理或其他轴处理。 */
    if (first_error != HOST_SERVICE_OK) {
        remember_error(service, first_error);
    }
    return HOST_SERVICE_OK;
}

static int drain_completions(
    struct host_service *service,
    uint32_t now_ms,
    int *first_error)
{
    struct host_motor_completion completion;
    int ret;

    if (service == NULL || first_error == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    for (;;) {
        struct host_motor_job *job = NULL;
        bool *valid = NULL;
        enum pending_job_slot slot;
        struct host_protocol_frame response;
        bool has_response = false;

        ret = host_motor_job_port_pop_completion(service->job_port,
                                                 &completion);
        if (ret == HOST_MOTOR_PORT_ERR_EMPTY) {
            break;
        }
        if (ret != HOST_MOTOR_PORT_OK) {
            remember_error(service, ret);
            if (*first_error == HOST_SERVICE_OK) {
                *first_error = ret;
            }
            break;
        }

        slot = find_pending_job(service, &completion, &job, &valid);
        if (slot == PENDING_JOB_NONE || job == NULL || valid == NULL) {
            remember_error(service, HOST_SERVICE_ERR_COMPLETION);
            if (*first_error == HOST_SERVICE_OK) {
                *first_error = HOST_SERVICE_ERR_COMPLETION;
            }
            continue;
        }
        *valid = false;
        capture_watchdog_snapshot(service, &completion);

        switch (slot) {
        case PENDING_JOB_STATUS:
            ret = complete_status_completion(service, &completion);
            break;
        case PENDING_JOB_WATCHDOG:
            ret = complete_watchdog_completion(service, &completion, job,
                                               now_ms);
            break;
        case PENDING_JOB_COMMAND:
        case PENDING_JOB_USER_SAFETY:
            ret = complete_command_completion(service, &completion,
                                               &response, &has_response);
            break;
        case PENDING_JOB_NONE:
        default:
            ret = HOST_SERVICE_ERR_COMPLETION;
            break;
        }
        if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
            remember_error(service, ret);
            if (*first_error == HOST_SERVICE_OK) {
                *first_error = ret;
            }
        }
    }
    return *first_error;
}

static void set_job_response_metadata(
    struct host_motor_job *job,
    struct host_motor_completion *completion,
    enum host_motor_job_source source,
    enum host_motor_job_response_kind response_kind,
    bool response_required)
{
    job->source = source;
    job->response_kind = response_kind;
    job->response_required = response_required;
    completion->source = source;
    completion->response_kind = response_kind;
    completion->response_required = response_required;
}

static int process_request(
    struct host_service *service,
    const struct host_protocol_frame *request,
    uint32_t now_ms,
    struct host_protocol_frame *response,
    bool *has_response)
{
    struct host_motor_job job;
    struct host_motor_completion completion;
    struct host_motor_job *pending_job;
    bool *pending_valid;
    bool immediate_response = false;
    bool needs_execution = false;
    int ret;

    if (service == NULL || request == NULL || response == NULL ||
        has_response == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    *has_response = false;

    ret = host_dispatch_prepare(&service->dispatch, request, now_ms, &job,
                                &completion, &needs_execution);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }

    set_job_response_metadata(
        &job, &completion, HOST_MOTOR_JOB_SOURCE_COMMAND,
        completion.response_required ? HOST_MOTOR_JOB_RESPONSE_COMMAND
                                     : HOST_MOTOR_JOB_RESPONSE_NONE,
        completion.response_required);

    if (!needs_execution) {
        capture_watchdog_snapshot(service, &completion);
        ret = complete_command_completion(service, &completion, response,
                                          &immediate_response);
        *has_response = false;
        return ret;
    }

    if (host_motor_job_operation_is_safety(job.operation)) {
        pending_job = &service->pending_user_safety;
        pending_valid = &service->pending_user_safety_valid;
    } else {
        pending_job = &service->pending_command;
        pending_valid = &service->pending_command_valid;
    }

    ret = submit_job_through_port(service, &job, pending_job, pending_valid);
    if (ret != HOST_MOTOR_PORT_OK) {
        make_port_error_completion(&job, ret, &completion);
        capture_watchdog_snapshot(service, &completion);
        ret = complete_command_completion(service, &completion, response,
                                          &immediate_response);
        *has_response = false;
        return ret;
    }

    /* 事务尚未完成；后续 drain_completions() 才能生成响应。 */
    return HOST_SERVICE_OK;
}

/*
 * 看门狗锁存后的保护动作通过内部 STOP_ALL Job 排入安全路径。只在收到
 * 匹配 Completion 后记录“已尝试”；端口提交失败时留待下一轮重试。
 */
static void watchdog_stop_mark_port_failure(
    struct host_service *service,
    const struct host_motor_job *job,
    int port_error,
    uint32_t now_ms)
{
    uint16_t protocol_result;
    int motor_result;
    uint8_t axis;

    if (service == NULL || job == NULL) {
        return;
    }

    protocol_result = port_error_to_protocol_result(port_error);
    motor_result = protocol_result_to_motor_result(protocol_result);
    if (job->operation == HOST_MOTOR_JOB_STOP_ALL) {
        service->watchdog_stop_attempted = true;
        for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
            uint8_t bit = (uint8_t)(1U << axis);

            service->watchdog_stop_results[axis] = motor_result;
            if (service->watchdog_stop_attempts[axis] <
                HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS) {
                service->watchdog_stop_retry_mask |= bit;
            } else {
                service->watchdog_stop_retry_mask &= (uint8_t)~bit;
            }
        }
    } else if (job->operation == HOST_MOTOR_JOB_STOP &&
               job->axis >= 1U && job->axis <= HOST_DISPATCH_AXIS_COUNT) {
        axis = (uint8_t)(job->axis - 1U);
        service->watchdog_stop_results[axis] = motor_result;
        service->watchdog_stop_retry_mask &=
            (uint8_t)~(uint8_t)(1U << axis);
    }
    service->watchdog_stop_retry_after_ms =
        now_ms + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS;
    remember_error(service, port_error);
}

/*
 * 看门狗保护先提交一次 STOP_ALL；失败轴至多各补一次单轴 STOP，且尝试
 * 间隔不小于 100 ms。端口拒绝提交也计入尝试次数，避免队列故障导致忙循环。
 */
static int perform_watchdog_safety_stop(struct host_service *service,
                                        uint32_t now_ms)
{
    struct host_motor_job job;
    int ret;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!host_watchdog_is_latched(&service->watchdog) ||
        service->pending_watchdog_valid) {
        return HOST_SERVICE_OK;
    }

    host_motor_job_init(&job);
    job.valid = true;
    job.response_required = false;
    job.source = HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY;
    job.response_kind = HOST_MOTOR_JOB_RESPONSE_NONE;
    job.command = HOST_PROTOCOL_CMD_STOP;

    if (!service->watchdog_stop_attempted) {
        job.operation = HOST_MOTOR_JOB_STOP_ALL;
        job.command = HOST_PROTOCOL_CMD_STOP_ALL;
        job.axis = HOST_DISPATCH_BROADCAST_AXIS;

        /* 计数在提交前推进：提交失败同样是一次真实保护尝试。 */
        service->watchdog_stop_attempted = true;
        for (uint8_t axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
            if (service->watchdog_stop_attempts[axis] < UINT8_MAX) {
                ++service->watchdog_stop_attempts[axis];
            }
        }
        ret = submit_job_through_port(service, &job,
                                      &service->pending_watchdog,
                                      &service->pending_watchdog_valid);
        if (ret == HOST_MOTOR_PORT_OK) {
            service->pending_watchdog_generation =
                service->watchdog_generation;
            return HOST_SERVICE_OK;
        }

        watchdog_stop_mark_port_failure(service, &job, ret, now_ms);
        return ret;
    }

    if (service->watchdog_stop_retry_mask == 0U ||
        !time_reached(now_ms, service->watchdog_stop_retry_after_ms)) {
        return HOST_SERVICE_OK;
    }

    for (uint8_t axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        uint8_t bit = (uint8_t)(1U << axis);

        if ((service->watchdog_stop_retry_mask & bit) == 0U) {
            continue;
        }

        job.operation = HOST_MOTOR_JOB_STOP;
        job.axis = (uint8_t)(axis + 1U);
        service->watchdog_stop_retry_mask &= (uint8_t)~bit;
        if (service->watchdog_stop_attempts[axis] < UINT8_MAX) {
            ++service->watchdog_stop_attempts[axis];
        }
        service->watchdog_stop_retry_after_ms =
            now_ms + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS;
        ret = submit_job_through_port(service, &job,
                                      &service->pending_watchdog,
                                      &service->pending_watchdog_valid);
        if (ret == HOST_MOTOR_PORT_OK) {
            service->pending_watchdog_generation =
                service->watchdog_generation;
            return HOST_SERVICE_OK;
        }

        watchdog_stop_mark_port_failure(service, &job, ret, now_ms);
        return ret;
    }

    return HOST_SERVICE_OK;
}

static uint32_t rx_event_time(const struct host_transport_rx_event *event,
                              uint32_t fallback_ms)
{
    if (event == NULL || event->timestamp_valid == 0U ||
        !time_reached(fallback_ms, event->received_at_ms)) {
        return fallback_ms;
    }
    return event->received_at_ms;
}

static bool rx_event_is_heartbeat(
    const struct host_transport_rx_event *event)
{
    const struct host_protocol_frame *frame;

    if (event == NULL) {
        return false;
    }
    frame = &event->frame;
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK &&
           frame->type == HOST_PROTOCOL_TYPE_REQUEST &&
           frame->command == HOST_PROTOCOL_CMD_HEARTBEAT &&
           frame->axis == HOST_DISPATCH_BROADCAST_AXIS &&
           frame->payload_length == 0U;
}

/*
 * If a valid heartbeat was received before the current lease expired but has
 * not yet been processed, defer polling at the task's later timestamp. The RX
 * FIFO is still consumed in order, and every request is authorized against its
 * own receive timestamp. A malformed or late heartbeat never postpones expiry.
 */
static bool has_timely_queued_heartbeat(const struct host_service *service,
                                        uint32_t now_ms)
{
    struct host_transport_queue_status queue_status;
    size_t offset;

    if (service == NULL ||
        host_transport_get_queue_status(&service->transport, &queue_status) !=
            HOST_TRANSPORT_OK) {
        return false;
    }

    for (offset = 0U; offset < queue_status.rx_count; ++offset) {
        struct host_transport_rx_event event;
        uint32_t received_at_ms;

        if (host_transport_peek_rx_event(&service->transport, offset, &event) !=
            HOST_TRANSPORT_OK) {
            break;
        }
        if (!rx_event_is_heartbeat(&event)) {
            continue;
        }
        if (event.timestamp_valid != 0U &&
            !time_reached(now_ms, event.received_at_ms)) {
            continue;
        }

        received_at_ms = rx_event_time(&event, now_ms);
        if (host_watchdog_lease_active_at(&service->watchdog,
                                          received_at_ms)) {
            return true;
        }
    }
    return false;
}

static void poll_watchdog_and_stop(struct host_service *service,
                                   uint32_t now_ms,
                                   int *first_error)
{
    int ret;

    ret = host_watchdog_poll(&service->watchdog, now_ms);
    if (ret < HOST_WATCHDOG_OK) {
        remember_error(service, ret);
        if (first_error != NULL && *first_error == HOST_SERVICE_OK) {
            *first_error = ret;
        }
    }

    ret = perform_watchdog_safety_stop(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        /* 保护动作失败仅记录；不能阻断后续协议和其他轴处理。 */
        remember_error(service, ret);
    }
}

static int publish_status_frame(struct host_service *service,
                                 uint8_t axis,
                                 uint32_t now_ms)
{
    struct host_protocol_frame request;
    struct host_motor_job job;
    struct host_motor_completion completion;
    struct host_motor_job *pending_job;
    bool *pending_valid;
    bool needs_execution = false;
    int ret;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 0U,
                             HOST_PROTOCOL_CMD_GET_STATUS, axis);
    ret = host_dispatch_prepare(&service->dispatch, &request, now_ms, &job,
                                &completion, &needs_execution);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }

    set_job_response_metadata(&job, &completion,
                             HOST_MOTOR_JOB_SOURCE_STATUS,
                             HOST_MOTOR_JOB_RESPONSE_STATUS, true);

    if (!needs_execution) {
        capture_watchdog_snapshot(service, &completion);
        /* 统一状态完成路径，确保失败时也有固定状态块。 */
        return complete_status_completion(service, &completion);
    }

    pending_job = &service->pending_status[axis - 1U];
    pending_valid = &service->pending_status_valid[axis - 1U];
    if (*pending_valid) {
        return HOST_SERVICE_STATUS_DROPPED;
    }

    ret = submit_job_through_port(service, &job, pending_job, pending_valid);
    if (ret != HOST_MOTOR_PORT_OK) {
        make_port_error_completion(&job, ret, &completion);
        capture_watchdog_snapshot(service, &completion);
        return complete_status_completion(service, &completion);
    }

    return HOST_SERVICE_OK;
}

int host_service_init(
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_motor_job_port *job_port,
    uint32_t now_ms)
{
    int ret;

    if (service == NULL || axes == NULL || job_port == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (service->initialized) {
        return HOST_SERVICE_ERR_ALREADY_INITIALIZED;
    }

    memset(service, 0, sizeof(*service));
    service->job_port = job_port;

    ret = host_transport_init(&service->transport);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    ret = host_watchdog_init(&service->watchdog, now_ms,
                             HOST_SERVICE_WATCHDOG_TIMEOUT_MS);
    if (ret != HOST_WATCHDOG_OK) {
        return ret;
    }

    host_dispatch_init(&service->dispatch, axes, &service->watchdog);
    service->status_period_ms = HOST_SERVICE_STATUS_PERIOD_MS;
    service->next_status_ms = now_ms + service->status_period_ms;
    service->next_status_sequence = 0U;
    reset_watchdog_stop_results(service);
    service->last_error = HOST_SERVICE_OK;
    service->initialized = true;
    return HOST_SERVICE_OK;
}

int host_service_feed_rx(
    struct host_service *service,
    const uint8_t *data,
    size_t length)
{
    int ret;

    if (service == NULL || (data == NULL && length != 0U)) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    ret = host_transport_feed_rx(&service->transport, data, length);
    if (ret != HOST_TRANSPORT_OK) {
        remember_error(service, ret);
    }
    return ret;
}

int host_service_feed_rx_at(
    struct host_service *service,
    const uint8_t *data,
    size_t length,
    uint32_t received_at_ms)
{
    int ret;

    if (service == NULL || (data == NULL && length != 0U)) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    ret = host_transport_feed_rx_at(&service->transport, data, length,
                                    received_at_ms);
    if (ret != HOST_TRANSPORT_OK) {
        remember_error(service, ret);
    }
    return ret;
}

int host_service_publish_status(
    struct host_service *service,
    uint32_t now_ms)
{
    uint8_t axis;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    for (axis = 1U; axis <= HOST_DISPATCH_AXIS_COUNT; ++axis) {
        int ret = publish_status_frame(service, axis, now_ms);
        if (ret != HOST_SERVICE_OK &&
            ret != HOST_SERVICE_STATUS_DROPPED) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        } else if (ret == HOST_SERVICE_STATUS_DROPPED &&
                   first_error == HOST_SERVICE_OK) {
            first_error = HOST_SERVICE_STATUS_DROPPED;
        }

        /* 同步端口在 submit 后立即产生 Completion；逐轴排空可以避免
         * 一个共享同步端口在状态轮询中被下一轴误判为 BUSY。异步端口
         * 没有立即结果时这里只是一次非阻塞 drain。 */
        ret = drain_completions(service, now_ms, &first_error);
        if (ret != HOST_SERVICE_OK &&
            ret != HOST_SERVICE_STATUS_DROPPED) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        }
    }

    service->next_status_ms = now_ms + service->status_period_ms;
    return first_error;
}

int host_service_process(struct host_service *service, uint32_t now_ms)
{
    struct host_transport_rx_event event;
    size_t processed_events = 0U;
    int first_error = HOST_SERVICE_OK;
    int ret;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    ret = flush_pending_responses(service);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        first_error = ret;
    }

    /* 先消费上一轮已完成的 Job；异步端口不会在这里等待。 */
    ret = drain_completions(service, now_ms, &first_error);
    if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
        remember_error(service, ret);
    }
    ret = flush_pending_responses(service);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    /*
     * Do not expire a lease before processing a valid heartbeat that was
     * already received on time but delayed in the RX queue. If no such event
     * exists, expire and stop before stale queued motion can execute.
     */
    if (!has_timely_queued_heartbeat(service, now_ms)) {
        poll_watchdog_and_stop(service, now_ms, &first_error);
        /* 同步端口会在 submit 后立即完成保护 Job；异步端口留给后续轮询。 */
        ret = drain_completions(service, now_ms, &first_error);
        if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
            remember_error(service, ret);
        }
        ret = flush_pending_responses(service);
        if (ret != HOST_SERVICE_OK) {
            remember_error(service, ret);
        }
    }

    while (processed_events < HOST_SERVICE_RX_EVENT_BUDGET) {
        bool response_available = false;

        /* 先检查队首，响应空间不足时保留原事件，避免消费后丢最终响应。 */
        ret = host_transport_peek_rx_event(&service->transport, 0U, &event);
        if (ret == HOST_TRANSPORT_ERR_RX_EMPTY) {
            break;
        }
        if (ret != HOST_TRANSPORT_OK) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
            break;
        }

        if (!rx_event_is_no_response_request(&event)) {
            ret = response_capacity_available(service, &response_available);
            if (ret != HOST_SERVICE_OK) {
                remember_error(service, ret);
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
                break;
            }
            if (!response_available) {
                break;
            }
        }

        ret = flush_pending_responses(service);
        if (ret != HOST_SERVICE_OK) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
            break;
        }

        ret = host_transport_pop_rx_event(&service->transport, &event);
        if (ret != HOST_TRANSPORT_OK) {
            if (ret != HOST_TRANSPORT_ERR_RX_EMPTY) {
                remember_error(service, ret);
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
            }
            break;
        }
        ++processed_events;

        {
            const struct host_protocol_frame *request = &event.frame;
            uint32_t request_time_ms = rx_event_time(&event, now_ms);
            struct host_protocol_frame response;
            bool has_response = false;

            ret = process_request(service, request, request_time_ms, &response,
                                  &has_response);
            if (ret != HOST_PROTOCOL_OK) {
                remember_error(service, ret);
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
            }

            /* 请求处理可能使看门狗进入锁存，补做一次内部安全 Job。 */
            {
                int safety_ret = perform_watchdog_safety_stop(service, now_ms);
                if (safety_ret != HOST_SERVICE_OK) {
                    remember_error(service, safety_ret);
                    if (first_error == HOST_SERVICE_OK) {
                        first_error = safety_ret;
                    }
                }
            }

            /* process_request() 的完成路径已经负责立即响应；保留这个
             * 防御性分支，兼容未来只准备不入队的实现。 */
            if (has_response) {
                ret = enqueue_response(service, &response);
                if (ret != HOST_SERVICE_OK) {
                    remember_error(service, ret);
                    if (first_error == HOST_SERVICE_OK) {
                        first_error = ret;
                    }
                }
            }

            ret = flush_pending_responses(service);
            if (ret != HOST_SERVICE_OK) {
                remember_error(service, ret);
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
            }

            /* 让同步端口的结果在下一条请求前完成匹配；异步端口只消费
             * 当前已经产生的 Completion。 */
            ret = drain_completions(service, now_ms, &first_error);
            if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
                remember_error(service, ret);
            }
            ret = flush_pending_responses(service);
            if (ret != HOST_SERVICE_OK) {
                remember_error(service, ret);
            }
        }
    }

    /*
     * RX 预算耗尽或响应背压时，如果队列中仍有按时到达的合法心跳，先让
     * 下一轮按 FIFO 消费它；不能仅因本轮处理预算触顶而误锁存看门狗。
     */
    if (!has_timely_queued_heartbeat(service, now_ms)) {
        poll_watchdog_and_stop(service, now_ms, &first_error);
    }
    ret = drain_completions(service, now_ms, &first_error);
    if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
        remember_error(service, ret);
    }
    ret = flush_pending_responses(service);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    if (time_reached(now_ms, service->next_status_ms)) {
        ret = host_service_publish_status(service, now_ms);
        if (ret != HOST_SERVICE_OK && first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    return first_error;
}

int host_service_pop_tx_bytes(
    struct host_service *service,
    uint8_t *buffer,
    size_t capacity,
    size_t *length)
{
    if (service == NULL || buffer == NULL || length == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return host_transport_pop_tx_bytes(&service->transport, buffer, capacity,
                                       length);
}

int host_service_last_error(const struct host_service *service)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return service->last_error;
}
