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
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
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
    enum host_transport_tx_priority priority =
        command_is_safety(response->command)
            ? HOST_TRANSPORT_TX_PRIORITY_SAFETY
            : HOST_TRANSPORT_TX_PRIORITY_RESPONSE;

    return host_transport_enqueue_tx_frame(&service->transport, response,
                                           priority);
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
 * 提交后立刻消费当前阶段同步端口产生的 Completion。真正跨任务端口需要
 * 后续加入 pending Job 表；当前迁移阶段若没有对应结果，绝不伪造成功响应。
 */
static int execute_job_through_port(
    struct host_service *service,
    struct host_motor_job *job,
    struct host_motor_completion *completion)
{
    int ret;

    if (service == NULL || job == NULL || completion == NULL || !job->valid) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    if (host_motor_job_operation_is_safety(job->operation)) {
        ret = host_motor_job_port_submit_safety(service->job_port, job);
    } else {
        ret = host_motor_job_port_submit(service->job_port, job);
    }
    if (ret != HOST_MOTOR_PORT_OK) {
        make_port_error_completion(job, ret, completion);
        /* 即使提交失败，状态上报也必须携带当前看门狗快照。 */
        capture_watchdog_snapshot(service, completion);
        return HOST_SERVICE_OK;
    }

    ret = host_motor_job_port_pop_completion(service->job_port, completion);
    if (ret != HOST_MOTOR_PORT_OK ||
        !completion_matches_job(completion, job)) {
        return HOST_SERVICE_ERR_COMPLETION;
    }
    capture_watchdog_snapshot(service, completion);
    return HOST_SERVICE_OK;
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
    bool needs_execution = false;
    int ret;

    ret = host_dispatch_prepare(&service->dispatch, request, now_ms, &job,
                                &completion, &needs_execution);
    if (ret != HOST_PROTOCOL_OK) {
        *has_response = false;
        return ret;
    }

    set_job_response_metadata(
        &job, &completion, HOST_MOTOR_JOB_SOURCE_COMMAND,
        completion.response_required ? HOST_MOTOR_JOB_RESPONSE_COMMAND
                                     : HOST_MOTOR_JOB_RESPONSE_NONE,
        completion.response_required);

    if (needs_execution) {
        ret = execute_job_through_port(service, &job, &completion);
        if (ret != HOST_SERVICE_OK) {
            *has_response = false;
            return ret;
        }
    } else {
        capture_watchdog_snapshot(service, &completion);
    }

    return host_dispatch_complete(&completion, response, has_response);
}

/*
 * 看门狗锁存后的保护动作通过内部 STOP_ALL Job 排入安全路径。只在收到
 * 匹配 Completion 后记录“已尝试”；端口提交失败时留待下一轮重试。
 */
static int perform_watchdog_safety_stop(struct host_service *service)
{
    struct host_motor_job job;
    struct host_motor_completion completion;
    uint8_t axis;
    int first_error = HOST_SERVICE_OK;
    int ret;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!host_watchdog_is_latched(&service->watchdog) ||
        service->watchdog_stop_attempted) {
        return HOST_SERVICE_OK;
    }

    host_motor_job_init(&job);
    job.valid = true;
    job.response_required = false;
    job.source = HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY;
    job.response_kind = HOST_MOTOR_JOB_RESPONSE_NONE;
    job.operation = HOST_MOTOR_JOB_STOP_ALL;
    job.command = HOST_PROTOCOL_CMD_STOP_ALL;
    job.axis = HOST_DISPATCH_BROADCAST_AXIS;

    ret = execute_job_through_port(service, &job, &completion);
    if (ret != HOST_SERVICE_OK) {
        return ret;
    }
    if (completion.protocol_result_valid &&
        completion.protocol_result != HOST_PROTOCOL_RESULT_OK) {
        return HOST_SERVICE_ERR_PORT;
    }

    service->watchdog_stop_attempted = true;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        service->watchdog_stop_results[axis] = completion.stop_results[axis];
        if (completion.stop_results[axis] != MOTOR_OK &&
            first_error == HOST_SERVICE_OK) {
            first_error = completion.stop_results[axis];
        }
    }
    return first_error;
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

    ret = perform_watchdog_safety_stop(service);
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
    struct host_protocol_frame response;
    struct host_motor_job job;
    struct host_motor_completion completion;
    bool needs_execution = false;
    bool has_response = false;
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
    if (needs_execution) {
        ret = execute_job_through_port(service, &job, &completion);
        if (ret != HOST_SERVICE_OK) {
            return ret;
        }
    } else {
        capture_watchdog_snapshot(service, &completion);
    }

    ret = host_dispatch_complete(&completion, &response, &has_response);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (!has_response ||
        completion.response_kind != HOST_MOTOR_JOB_RESPONSE_STATUS) {
        return HOST_PROTOCOL_ERR_CALLBACK;
    }

    /*
     * type=0x82 状态上报必须始终携带固定 40 字节 payload。GET_STATUS
     * 失败时，普通完成器给出 result:u16；这里重包装为固定状态块，清除
     * 业务有效位，避免把无效字段的 0 当成真实测量值。
     */
    if (response.payload_length != HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE) {
        struct host_status_reporter_snapshot snapshot = {0};
        uint16_t result;

        if (response.payload_length != sizeof(result)) {
            return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        result = (uint16_t)response.payload[0] |
                 (uint16_t)((uint16_t)response.payload[1] << 8U);
        snapshot.result = result;
        snapshot.watchdog_state_valid = completion.watchdog_state_valid;
        snapshot.watchdog_latched = completion.watchdog_latched;
        ret = host_status_reporter_build_payload(
            &snapshot, response.payload, sizeof(response.payload));
        if (ret != HOST_PROTOCOL_OK) {
            return ret;
        }
        response.payload_length = HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE;
    }

    response.type = HOST_PROTOCOL_TYPE_STATUS;
    response.sequence = service->next_status_sequence++;
    return host_transport_enqueue_tx_frame(
        &service->transport, &response,
        HOST_TRANSPORT_TX_PRIORITY_STATUS);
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
        if (ret != HOST_TRANSPORT_OK &&
            ret != HOST_TRANSPORT_STATUS_DROPPED) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        } else if (ret == HOST_TRANSPORT_STATUS_DROPPED &&
                   first_error == HOST_SERVICE_OK) {
            first_error = HOST_SERVICE_STATUS_DROPPED;
        }
    }

    service->next_status_ms = now_ms + service->status_period_ms;
    return first_error;
}

int host_service_process(struct host_service *service, uint32_t now_ms)
{
    struct host_transport_rx_event event;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    /*
     * Do not expire a lease before processing a valid heartbeat that was
     * already received on time but delayed in the RX queue. If no such event
     * exists, expire and stop before stale queued motion can execute.
     */
    if (!has_timely_queued_heartbeat(service, now_ms)) {
        poll_watchdog_and_stop(service, now_ms, &first_error);
    }

    for (;;) {
        int ret = host_transport_pop_rx_event(&service->transport, &event);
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
                continue;
            }

            /* 请求处理可能使看门狗进入锁存，补做一次内部安全 Job。 */
            ret = perform_watchdog_safety_stop(service);
            if (ret != HOST_SERVICE_OK) {
                remember_error(service, ret);
            }

            /* CLEAR_WATCHDOG 成功后允许下一次锁存重新执行保护动作。 */
            if (request->command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG &&
                !host_watchdog_is_latched(&service->watchdog)) {
                reset_watchdog_stop_results(service);
            }

            if (has_response) {
                ret = enqueue_response(service, &response);
                if (ret != HOST_TRANSPORT_OK) {
                    remember_error(service, ret);
                    if (first_error == HOST_SERVICE_OK) {
                        first_error = ret;
                    }
                }
            }
        }
    }

    /* Catch expiry even when the current service pass deferred its first poll. */
    poll_watchdog_and_stop(service, now_ms, &first_error);

    if (time_reached(now_ms, service->next_status_ms)) {
        int ret = host_service_publish_status(service, now_ms);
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
