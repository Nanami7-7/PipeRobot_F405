/**
 * @file    host_service.c
 * @brief   USART1 主机协议的任务级业务编排。
 */
#include "host_service.h"
#include "diagnostics_worker.h"
#include "host_status_reporter.h"

#include <string.h>

#define HOST_SERVICE_FAULT_CODE_STATE UINT32_C(0x80000001)

/* Temporary bring-up observability (read over SWD). */
volatile int32_t g_dbg_durable_status = -99;
volatile uint8_t g_dbg_durable_kind = 0U;
volatile uint8_t g_dbg_durable_aux = 0U;
volatile uint16_t g_dbg_durable_seq = 0U;

static uint32_t storage_token(struct host_service *service);
static void observe_axis_fault(struct host_service *service,
                               uint8_t axis,
                               bool fault,
                               uint32_t fault_code);
static int perform_fault_safety_stop(struct host_service *service,
                                     uint32_t now_ms);
static int poll_fault_events(struct host_service *service, uint32_t now_ms);
static int complete_fault_stop_completion(
    struct host_service *service,
    const struct host_motor_completion *completion,
    const struct host_motor_job *job,
    uint32_t now_ms);

static bool time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static int16_t prefault_error_value(int error)
{
    if (error > INT16_MAX) {
        return INT16_MAX;
    }
    if (error < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)error;
}

static void sample_prefault_history(struct host_service *service,
                                    uint32_t now_ms)
{
    struct diagnostics_prefault_sample sample = {0};
    struct diagnostics_state state;
    struct aux_io_status aux_status;
    uint8_t axis;

    if (service == NULL ||
        !time_reached(now_ms, service->next_prefault_sample_ms)) {
        return;
    }

    sample.timestamp_ms = now_ms;
    if (service->valid_heartbeat_seen) {
        sample.valid_fields |= DIAGNOSTICS_PREFAULT_VALID_HEARTBEAT;
        sample.health.heartbeat = service->watchdog.last_heartbeat_ms;
    }
    sample.valid_fields |= DIAGNOSTICS_PREFAULT_VALID_WATCHDOG |
                           DIAGNOSTICS_PREFAULT_VALID_TASK_HEALTH;
    sample.health.watchdog_state =
        (uint32_t)host_watchdog_get_state(&service->watchdog);
    sample.health.task_health = service->prefault_task_health;

    if (service->diagnostic_service.diagnostics != NULL &&
        diagnostics_get_state_at(service->diagnostic_service.diagnostics,
                                 now_ms, &state) == DIAGNOSTICS_OK) {
        for (axis = 0U; axis < DIAGNOSTICS_AXIS_COUNT; ++axis) {
            sample.axes[axis] = state.axes[axis];
        }
        sample.axis4 = state.dc;
        sample.valid_fields |= DIAGNOSTICS_PREFAULT_VALID_AXIS_1 |
                               DIAGNOSTICS_PREFAULT_VALID_AXIS_2 |
                               DIAGNOSTICS_PREFAULT_VALID_AXIS_3 |
                               DIAGNOSTICS_PREFAULT_VALID_AXIS_4;
    }

    if (service->aux_service.io != NULL &&
        aux_io_get_status(service->aux_service.io, now_ms,
                           &aux_status) == AUX_IO_OK) {
        sample.valid_fields |= DIAGNOSTICS_PREFAULT_VALID_AUX;
        sample.aux.request = (uint8_t)aux_status.requested_motion;
        sample.aux.state = (uint8_t)aux_status.state;
        sample.aux.output_bits =
            (uint8_t)((aux_status.q0_0_level
                           ? DIAGNOSTICS_AUX_OUTPUT_Q0_0 : 0U) |
                      (aux_status.q0_1_level
                           ? DIAGNOSTICS_AUX_OUTPUT_Q0_1 : 0U) |
                      (aux_status.camera_light_on
                           ? DIAGNOSTICS_AUX_OUTPUT_CAMERA_LIGHT : 0U));
        sample.aux.dead_time_ms =
            aux_status.dead_time_remaining_ms > UINT16_MAX
                ? UINT16_MAX
                : (uint16_t)aux_status.dead_time_remaining_ms;
        sample.aux.last_error = prefault_error_value(aux_status.last_error);
    }

    if (diagnostics_prefault_push(&service->prefault_history, &sample) ==
        DIAGNOSTICS_PREFAULT_OK) {
        service->next_prefault_sample_ms =
            now_ms + HOST_SERVICE_PREFAULT_SAMPLE_PERIOD_MS;
    }
}

static void reset_watchdog_stop_results(struct host_service *service)
{
    uint8_t axis;
    bool preserve_pending_diagnostic;

    if (service == NULL) {
        return;
    }

    /* CLEAR_WATCHDOG resets safety state, not an unsubmitted evidence snapshot. */
    preserve_pending_diagnostic =
        service->watchdog_diagnostic_pending &&
        !service->watchdog_diagnostic_submitted;

    /*
     * CLEAR_WATCHDOG may complete after the diagnostic event was submitted.
     * Forget that worker token before dropping the in-memory bookkeeping;
     * otherwise the completion becomes orphaned and can accumulate across
     * repeated watchdog cycles.
     */
    if (service->watchdog_diagnostic_pending &&
        service->watchdog_diagnostic_submitted &&
        service->diagnostic_service.worker != NULL) {
        diagnostics_worker_forget(service->diagnostic_service.worker,
                                  service->watchdog_diagnostic_token,
                                  service->watchdog_diagnostic_generation);
    }

    service->watchdog_stop_attempted = false;
    service->watchdog_aux_safety_applied = false;
    service->watchdog_dc_safety_applied = false;
    service->watchdog_dc_stop_result = MOTOR_ERR_NOT_CONFIGURED;
    if (!preserve_pending_diagnostic) {
        service->watchdog_diagnostic_recorded = false;
        service->watchdog_diagnostic_pending = false;
        service->watchdog_diagnostic_submitted = false;
        memset(&service->watchdog_diagnostic_event, 0,
               sizeof(service->watchdog_diagnostic_event));
        service->watchdog_diagnostic_token = 0U;
        service->watchdog_diagnostic_generation = 0U;
        service->watchdog_diagnostic_retry_after_ms = 0U;
        service->watchdog_diagnostic_retries = 0U;
        service->watchdog_diagnostic_last_error = DIAGNOSTICS_OK;
    } else {
        service->watchdog_diagnostic_recorded = false;
        service->watchdog_diagnostic_submitted = false;
    }
    service->watchdog_stop_retry_mask = 0U;
    service->watchdog_stop_retry_after_ms = 0U;
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        service->watchdog_stop_attempts[axis] = 0U;
        service->watchdog_stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
    }
}

static bool command_is_safety(uint8_t command)
{
    return command == HOST_PROTOCOL_CMD_STOP ||
           command == HOST_PROTOCOL_CMD_STOP_ALL ||
           command == HOST_PROTOCOL_CMD_STOP_VEHICLE ||
           command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG;
}

static void remember_error(struct host_service *service, int error)
{
    if (service != NULL && error != HOST_SERVICE_OK &&
        error != HOST_SERVICE_STATUS_DROPPED) {
        service->last_error = error;
    }
}

/* 把一帧尽力广播到第二条主机链路（transport2）；未初始化则跳过。
 * transport1 仍是可靠主链路，transport2 入队失败不影响主链路。 */
static void enqueue_secondary_tx(struct host_service *service,
                                 const struct host_protocol_frame *frame,
                                 enum host_transport_tx_priority priority)
{
    if (service->transport2.initialized) {
        (void)host_transport_enqueue_tx_frame(&service->transport2, frame,
                                              priority);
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
        enqueue_secondary_tx(service, response, priority);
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
        enqueue_secondary_tx(service, response, priority);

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
    if (service->pending_durable_valid) ++occupied;
    if (service->diagnostic_service.persistence_pending) ++occupied;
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
        for (axis = 0U; axis < HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT; ++axis) {
            completion->stop_results[axis] = axis == 3U && job->dc_stop_preexecuted ? job->dc_stop_result : completion->motor_result;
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
    PENDING_JOB_FAULT,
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
        if (service->pending_internal_safety_kind ==
            HOST_INTERNAL_SAFETY_NONE) {
            return PENDING_JOB_NONE;
        }
        *job = &service->pending_watchdog;
        *valid = &service->pending_watchdog_valid;
        if (!*valid || !completion_matches_job(completion, *job)) {
            return PENDING_JOB_NONE;
        }
        return service->pending_internal_safety_kind ==
                       HOST_INTERNAL_SAFETY_FAULT
                   ? PENDING_JOB_FAULT
                   : PENDING_JOB_WATCHDOG;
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

static uint8_t motion_kind(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_ENABLE: return DIAGNOSTICS_MOTION_ENABLE;
    case HOST_PROTOCOL_CMD_DISABLE: return DIAGNOSTICS_MOTION_DISABLE;
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE: return DIAGNOSTICS_MOTION_MOVE_RELATIVE;
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE: return DIAGNOSTICS_MOTION_MOVE_ABSOLUTE;
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE_DEGREES: return DIAGNOSTICS_MOTION_MOVE_RELATIVE;
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE_DEGREES: return DIAGNOSTICS_MOTION_MOVE_ABSOLUTE;
    case HOST_PROTOCOL_CMD_SET_VELOCITY: return DIAGNOSTICS_MOTION_SET_VELOCITY;
    case HOST_PROTOCOL_CMD_SET_DC_OUTPUT: return DIAGNOSTICS_MOTION_SET_DC_OUTPUT;
    case HOST_PROTOCOL_CMD_SET_VEHICLE: return DIAGNOSTICS_MOTION_SET_VEHICLE;
    case HOST_PROTOCOL_CMD_STOP_VEHICLE: return DIAGNOSTICS_MOTION_STOP;
    case HOST_PROTOCOL_CMD_STOP: return DIAGNOSTICS_MOTION_STOP;
    case HOST_PROTOCOL_CMD_STOP_ALL: return DIAGNOSTICS_MOTION_STOP_ALL;
    case HOST_PROTOCOL_CMD_AUX_FORWARD: return DIAGNOSTICS_MOTION_AUX_FORWARD;
    case HOST_PROTOCOL_CMD_AUX_REVERSE: return DIAGNOSTICS_MOTION_AUX_REVERSE;
    case HOST_PROTOCOL_CMD_AUX_STOP: return DIAGNOSTICS_MOTION_AUX_STOP;
    default: return DIAGNOSTICS_MOTION_NONE;
    }
}
static bool motion_requires_commit(uint8_t command)
{
    return command == HOST_PROTOCOL_CMD_ENABLE || command == HOST_PROTOCOL_CMD_MOVE_RELATIVE ||
        command == HOST_PROTOCOL_CMD_MOVE_RELATIVE_DEGREES || command == HOST_PROTOCOL_CMD_MOVE_ABSOLUTE ||
        command == HOST_PROTOCOL_CMD_MOVE_ABSOLUTE_DEGREES || command == HOST_PROTOCOL_CMD_SET_VELOCITY ||
        command == HOST_PROTOCOL_CMD_SET_DC_OUTPUT || command == HOST_PROTOCOL_CMD_SET_VEHICLE ||
        command == HOST_PROTOCOL_CMD_AUX_FORWARD || command == HOST_PROTOCOL_CMD_AUX_REVERSE;
}
static uint32_t storage_token(struct host_service *service)
{
    ++service->next_storage_token;
    /* Diagnostic CLEAR uses its own high-bit token namespace. */
    service->next_storage_token &= UINT32_C(0x7fffffff);
    if (service->next_storage_token == 0U) service->next_storage_token = 1U;
    return service->next_storage_token;
}
static void build_motion_log(const struct host_motor_job *job,
                             struct diagnostics_motion_command *log, uint16_t result)
{
    memset(log, 0, sizeof(*log));
    log->sequence = job->sequence; log->timestamp_ms = job->received_at_ms;
    log->axis = job->axis; log->type = motion_kind(job->command); log->result = result;
    if (job->operation == HOST_MOTOR_JOB_MOVE_RELATIVE || job->operation == HOST_MOTOR_JOB_MOVE_ABSOLUTE)
        log->position = job->argument.position;
    if (job->operation == HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES ||
        job->operation == HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES)
        log->position = job->argument.degrees;
    if (job->operation == HOST_MOTOR_JOB_SET_VELOCITY) log->velocity = job->argument.velocity;
    /* For PWM entries velocity stores open-loop permille, position the direction/mode. */
    if (job->operation == HOST_MOTOR_JOB_SET_DC_OUTPUT || job->operation == HOST_MOTOR_JOB_SET_VEHICLE) {
        log->position = job->argument.dc_output.mode;
        log->velocity = job->argument.dc_output.duty_permille;
    }
}
static void record_motion_result(struct host_service *service, const struct host_motor_job *job, uint16_t result)
{
    struct diagnostics_motion_command log;
    uint32_t token;
    if (service->storage_worker == NULL || job->source != HOST_MOTOR_JOB_SOURCE_COMMAND ||
        motion_kind(job->command) == DIAGNOSTICS_MOTION_NONE) return;
    build_motion_log(job, &log, result);
    token = storage_token(service);
    if (diagnostics_worker_submit_motion(service->storage_worker, &log, token, service->safety_generation) == DIAGNOSTICS_OK)
        diagnostics_worker_forget(service->storage_worker, token, service->safety_generation);
    else remember_error(service, HOST_PROTOCOL_RESULT_STORAGE);
}
static int response_result(struct host_service *service, const struct host_protocol_frame *request, uint16_t result)
{
    struct host_protocol_frame response;
    host_protocol_frame_init(&response, HOST_PROTOCOL_TYPE_RESPONSE, request->sequence, request->command, request->axis);
    response.payload_length = 2U;
    (void)host_protocol_payload_write_u16(response.payload, sizeof(response.payload), 0U, result);
    return enqueue_response(service, &response);
}
static void cancel_durable_motion(struct host_service *service, uint16_t result)
{
    if (!service->pending_durable_valid) return;
    if (service->storage_worker != NULL)
        diagnostics_worker_forget(service->storage_worker, service->pending_durable_token, service->pending_durable_generation);
    service->pending_durable_valid = false;
    (void)response_result(service, &service->pending_durable_request, result);
    record_motion_result(service, &service->pending_durable_job, result);
}
static int stage_durable_motion(struct host_service *service, const struct host_protocol_frame *request,
                                const struct host_motor_job *job, bool aux, uint32_t now_ms)
{
    struct diagnostics_motion_command log;
    uint32_t token;
    int ret;
    if (service->pending_durable_valid) return response_result(service, request, HOST_PROTOCOL_RESULT_BUSY);
    if (service->storage_worker == NULL)
        return response_result(service, request, HOST_PROTOCOL_RESULT_STORAGE);
    build_motion_log(job, &log, HOST_PROTOCOL_RESULT_BUSY);
    token = storage_token(service);
    ret = diagnostics_worker_submit_motion(service->storage_worker, &log, token, service->safety_generation);
    if (ret != DIAGNOSTICS_OK) return response_result(service, request, HOST_PROTOCOL_RESULT_STORAGE);
    service->pending_durable_valid = true;
    service->pending_durable_aux = aux;
    service->pending_durable_token = token;
    service->pending_durable_generation = service->safety_generation;
    service->pending_durable_at_ms = now_ms;
    service->pending_durable_job = *job;
    service->pending_durable_request = *request;
    return HOST_SERVICE_OK;
}
static int poll_durable_motion(struct host_service *service, uint32_t now_ms)
{
    struct diagnostics_worker_completion stored;
    struct host_motor_completion completion;
    struct host_protocol_frame response;
    struct host_motor_job job;
    bool has_response = false;
    int ret;
    if (!service->pending_durable_valid || service->storage_worker == NULL) return HOST_SERVICE_OK;
    /* Bounded commit: a storage worker that keeps retrying must not hold the
     * motion command (and its response) open indefinitely.  Reply STORAGE and
     * release the slot; the worker forget marks the stale job as silent. */
    if (time_reached(now_ms, service->pending_durable_at_ms +
                             HOST_SERVICE_DURABLE_COMMIT_TIMEOUT_MS)) {
        cancel_durable_motion(service, HOST_PROTOCOL_RESULT_STORAGE);
        return HOST_SERVICE_OK;
    }
    ret = diagnostics_worker_poll_token(service->storage_worker, service->pending_durable_token,
                                        service->pending_durable_generation, &stored);
    if (ret == DIAGNOSTICS_ERR_NOT_FOUND) return HOST_SERVICE_OK;
    if (ret != DIAGNOSTICS_OK) return HOST_SERVICE_ERR_COMPLETION;
    g_dbg_durable_status = stored.status;
    g_dbg_durable_kind = (uint8_t)stored.kind;
    g_dbg_durable_aux = service->pending_durable_aux ? 1U : 0U;
    g_dbg_durable_seq = service->pending_durable_request.sequence;
    job = service->pending_durable_job;
    service->pending_durable_valid = false;
    if (stored.status != DIAGNOSTICS_OK)
        return response_result(service, &service->pending_durable_request, HOST_PROTOCOL_RESULT_STORAGE);
    if (stored.generation != service->safety_generation ||
        !host_watchdog_is_ready(&service->watchdog) ||
        !host_watchdog_lease_active_at(&service->watchdog, now_ms)) {
        uint16_t result = host_watchdog_is_latched(&service->watchdog)
            ? HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED : HOST_PROTOCOL_RESULT_COMMAND_CANCELLED;
        record_motion_result(service, &job, result);
        return response_result(service, &service->pending_durable_request, result);
    }
    if (service->pending_durable_aux) {
        ret = host_aux_service_handle(&service->aux_service, &service->pending_durable_request,
                                      now_ms, &response, &has_response);
        if (ret == HOST_PROTOCOL_OK && has_response) {
            uint16_t result = (uint16_t)response.payload[0] | ((uint16_t)response.payload[1] << 8U);
            record_motion_result(service, &job, result);
            return enqueue_response(service, &response);
        }
        return ret;
    }
    ret = submit_job_through_port(service, &job, &service->pending_command, &service->pending_command_valid);
    if (ret != HOST_MOTOR_PORT_OK) {
        make_port_error_completion(&job, ret, &completion);
        record_motion_result(service, &job, completion.protocol_result);
        return response_result(service, &service->pending_durable_request, completion.protocol_result);
    }
    return HOST_SERVICE_OK;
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
        if (service->dispatch.dc != NULL) dc_motor_clear_watchdog(service->dispatch.dc);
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

static int complete_status_completion_internal(
    struct host_service *service,
    struct host_motor_completion *completion,
    uint32_t now_ms,
    bool emit_frame)
{
    struct host_protocol_frame response;
    bool has_response = false;
    int ret;

    if (service == NULL || completion == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    if (completion->axis == HOST_DISPATCH_LOGICAL_AXIS_COUNT &&
        completion->source == HOST_MOTOR_JOB_SOURCE_STATUS) {
        struct dc_motor_snapshot snapshot = completion->dc_status;
        uint32_t values[4];
        uint16_t words[4];
        if (!completion->dc_status_valid) memset(&snapshot, 0, sizeof(snapshot));
        snapshot.result = host_motor_job_map_motor_result(completion->motor_result);
        if (snapshot.result != HOST_PROTOCOL_RESULT_OK) {
            snapshot.valid_fields = snapshot.state_valid = snapshot.state_flags = 0U;
            snapshot.target_rpm = snapshot.voltage_mV = snapshot.fault_code = 0U;
        }
        /* An error/no-sample completion is reported with cleared validity,
         * but must not replace the last known-good diagnostic snapshot or
         * refresh its age. */
        if (service->diagnostic_service.diagnostics != NULL &&
            snapshot.result == HOST_PROTOCOL_RESULT_OK) {
            int diagnostics_ret = diagnostics_update_dc_status(
                service->diagnostic_service.diagnostics, &snapshot, now_ms);
            if (diagnostics_ret != DIAGNOSTICS_OK) {
                remember_error(service, diagnostics_ret);
            }
        }
        if (snapshot.result == HOST_PROTOCOL_RESULT_OK) {
            observe_axis_fault(
                service, 4U,
                (snapshot.state_flags & DC_MOTOR_STATE_FAULT) != 0U ||
                    ((snapshot.valid_fields & DC_MOTOR_VALID_FAULT) != 0U &&
                     snapshot.fault_code != 0U),
                snapshot.fault_code != 0U ? snapshot.fault_code
                                          : HOST_SERVICE_FAULT_CODE_STATE);
        }
        if (!emit_frame) {
            return HOST_SERVICE_OK;
        }
        host_protocol_frame_init(&response, HOST_PROTOCOL_TYPE_STATUS,
                                 service->next_status_sequence++,
                                 HOST_PROTOCOL_CMD_GET_STATUS, 4U);
        response.payload_length = 28U;
        words[0] = snapshot.result; words[1] = snapshot.valid_fields;
        words[2] = snapshot.state_valid; words[3] = snapshot.state_flags;
        values[0] = 0U; values[1] = 0U;
        values[2] = snapshot.voltage_mV; values[3] = snapshot.fault_code;
        for (size_t i = 0U; i < 4U; ++i) {
            response.payload[i*2U] = (uint8_t)words[i];
            response.payload[i*2U+1U] = (uint8_t)(words[i] >> 8U);
            for (size_t j = 0U; j < 4U; ++j)
                response.payload[8U+i*4U+j] = (uint8_t)(values[i] >> (8U*j));
        }
        response.payload[24U] = snapshot.output_mode;
        response.payload[25U] = (uint8_t)snapshot.applied_duty_permille;
        response.payload[26U] = (uint8_t)(snapshot.applied_duty_permille >> 8U);
        response.payload[27U] = 0U;
        ret = host_transport_enqueue_tx_frame(&service->transport, &response,
                                              HOST_TRANSPORT_TX_PRIORITY_STATUS);
        enqueue_secondary_tx(service, &response,
                             HOST_TRANSPORT_TX_PRIORITY_STATUS);
        return ret == HOST_TRANSPORT_STATUS_DROPPED ? HOST_SERVICE_STATUS_DROPPED : ret;
    }

    /* Keep the live three-axis diagnostic snapshot current from successful
     * feedback only. Failed/no-sample polls must not erase the last known data. */
    if (service->diagnostic_service.diagnostics != NULL &&
        completion->source == HOST_MOTOR_JOB_SOURCE_STATUS &&
        completion->response_kind == HOST_MOTOR_JOB_RESPONSE_STATUS &&
        completion->axis >= 1U && completion->axis <= DIAGNOSTICS_AXIS_COUNT &&
        completion->motor_result == MOTOR_OK && completion->status_valid) {
        const struct motor_status *status = &completion->status;
        const struct diagnostics_axis_status diagnostic_status = {
            .valid_fields = status->valid_fields,
            .state_flags = status->state_flags,
            .alarm_code = status->alarm_code,
            .position = status->position,
            .velocity = status->velocity,
            .current = status->current,
            .temperature = status->temperature,
        };
        int diagnostics_ret = diagnostics_update_axis_status(
            service->diagnostic_service.diagnostics,
            completion->axis,
            &diagnostic_status);
        if (diagnostics_ret != DIAGNOSTICS_OK) {
            remember_error(service, diagnostics_ret);
        }
        observe_axis_fault(
            service, completion->axis,
            (status->state_flags & MOTOR_STATE_FAULT) != 0U ||
                ((status->valid_fields & MOTOR_STATUS_VALID_ALARM) != 0U &&
                 status->alarm_code != 0U),
            status->alarm_code != 0U ? status->alarm_code
                                     : HOST_SERVICE_FAULT_CODE_STATE);
    }

    if (!emit_frame) {
        return HOST_SERVICE_OK;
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
    enqueue_secondary_tx(service, &response, HOST_TRANSPORT_TX_PRIORITY_STATUS);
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
        for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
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
               job->axis >= 1U && job->axis <= HOST_DISPATCH_LOGICAL_AXIS_COUNT) {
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
        if (slot == PENDING_JOB_COMMAND || slot == PENDING_JOB_USER_SAFETY) {
            uint16_t final_result = completion.cancelled ? completion.cancel_protocol_result :
                (completion.protocol_result_valid ? completion.protocol_result : host_motor_job_map_motor_result(completion.motor_result));
            record_motion_result(service, job, final_result);
        }
        capture_watchdog_snapshot(service, &completion);

        switch (slot) {
        case PENDING_JOB_STATUS:
            ret = complete_status_completion_internal(
                service, &completion, now_ms, completion.response_required);
            break;
        case PENDING_JOB_WATCHDOG:
            ret = complete_watchdog_completion(service, &completion, job,
                                               now_ms);
            break;
        case PENDING_JOB_FAULT:
            ret = complete_fault_stop_completion(service, &completion, job,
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
        if (completion.source == HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY) {
            service->pending_internal_safety_kind = HOST_INTERNAL_SAFETY_NONE;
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

static int diagnostic_tx_slot_available(const struct host_service *service,
                                         bool *available)
{
    struct host_transport_queue_status status;
    int ret;

    if (service == NULL || available == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    ret = host_transport_get_queue_status(&service->transport, &status);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    *available = status.tx_diagnostic_count <
                 status.tx_diagnostic_capacity;
    return HOST_SERVICE_OK;
}

static int publish_diagnostic_announcement(struct host_service *service,
                                          uint32_t now_ms)
{
    struct host_protocol_frame frame;
    bool slot_available = false;
    int ret;

    if (service == NULL ||
        !host_diagnostic_service_has_announcement(
            &service->diagnostic_service)) {
        return HOST_SERVICE_OK;
    }

    /* Do not arm a diagnostic fragment until its dedicated slot is free.
     * This keeps an unsent announcement from looking like an ACK-waiting
     * fragment and prevents STATUS latest-wins from evicting it. */
    ret = diagnostic_tx_slot_available(service, &slot_available);
    if (ret != HOST_SERVICE_OK || !slot_available) {
        return ret;
    }

    ret = host_diagnostic_service_build_announcement(
        &service->diagnostic_service, service->next_diagnostic_sequence,
        now_ms, &frame);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    ret = host_transport_enqueue_tx_frame(
        &service->transport, &frame,
        HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    ++service->next_diagnostic_sequence;
    host_diagnostic_service_mark_announcement_sent(
        &service->diagnostic_service);
    return HOST_SERVICE_OK;
}

static int poll_diagnostic_stream(struct host_service *service,
                                  uint32_t now_ms)
{
    struct host_transport_queue_status status;
    struct host_protocol_frame frame;
    bool has_frame = false;
    int ret;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    /* Also publish an announcement when diagnostics became ready after the
     * first valid heartbeat. The enqueue helper is idempotent while pending. */
    ret = publish_diagnostic_announcement(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        return ret;
    }

    ret = host_transport_get_queue_status(&service->transport, &status);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    /* The active frame must leave the queue before the diagnostic service is
     * allowed to advance its retry timer; otherwise it could create a second
     * copy while the first one is still waiting for UART service. */
    if (status.tx_diagnostic_count != 0U) {
        return HOST_SERVICE_OK;
    }

    ret = host_diagnostic_service_poll(
        &service->diagnostic_service, now_ms,
        service->next_diagnostic_sequence, &frame, &has_frame);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (!has_frame) {
        return HOST_SERVICE_OK;
    }

    ret = host_transport_enqueue_tx_frame(
        &service->transport, &frame,
        HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    ++service->next_diagnostic_sequence;
    return HOST_SERVICE_OK;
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

    if (host_aux_service_is_command(request->command)) {
        host_motor_job_init(&job);
        job.command = request->command; job.axis = request->axis; job.sequence = request->sequence;
        job.source = HOST_MOTOR_JOB_SOURCE_COMMAND; job.received_at_ms = now_ms;
        if (motion_requires_commit(request->command)) {
            if (service->fault_incident_active) {
                return response_result(service, request, HOST_PROTOCOL_RESULT_FAULT);
            }
            (void)host_watchdog_poll(&service->watchdog, now_ms);
            if (!host_watchdog_is_ready(&service->watchdog))
                return response_result(service, request, host_watchdog_is_latched(&service->watchdog) ?
                    HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED : HOST_PROTOCOL_RESULT_WATCHDOG_NOT_READY);
            if (request->command == HOST_PROTOCOL_CMD_AUX_REVERSE && service->pending_durable_valid &&
                service->pending_durable_request.command == HOST_PROTOCOL_CMD_AUX_FORWARD)
                cancel_durable_motion(service, HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
            if (HOST_SERVICE_MOTION_JOURNAL_ENABLED &&
                (service->storage_worker != NULL ||
                 service->require_motion_storage))
                return stage_durable_motion(service, request, &job, true, now_ms);
        }
        if (request->command == HOST_PROTOCOL_CMD_AUX_STOP) {
            ++service->safety_generation;
            cancel_durable_motion(service, HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
        }
        ret = host_aux_service_handle(&service->aux_service, request, now_ms, response, has_response);
        if (ret == HOST_PROTOCOL_OK && *has_response && motion_kind(request->command) != DIAGNOSTICS_MOTION_NONE)
            record_motion_result(service, &job, (uint16_t)response->payload[0] | ((uint16_t)response->payload[1] << 8U));
        return ret;
    }
    if (host_diagnostic_service_is_command(request->command)) {
        return host_diagnostic_service_handle(&service->diagnostic_service,
                                              request, response, has_response,
                                              now_ms);
    }

    /* A fault incident remains a motion lock until its diagnostic events are
     * durably accepted.  Safety commands and read-only requests are handled
     * below; only commands that can re-energize or move an actuator are
     * rejected here. */
    if (service->fault_incident_active &&
        motion_requires_commit(request->command)) {
        return response_result(service, request, HOST_PROTOCOL_RESULT_FAULT);
    }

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

    job.received_at_ms = now_ms;

    if (!needs_execution) {
        capture_watchdog_snapshot(service, &completion);
        ret = complete_command_completion(service, &completion, response,
                                          &immediate_response);
        if (ret == HOST_SERVICE_OK &&
            request->command == HOST_PROTOCOL_CMD_HEARTBEAT &&
            (!completion.protocol_result_valid ||
             completion.protocol_result == HOST_PROTOCOL_RESULT_OK)) {
            service->valid_heartbeat_seen = true;
            host_diagnostic_service_note_valid_heartbeat(
                &service->diagnostic_service);
            ret = publish_diagnostic_announcement(service, now_ms);
        }
        *has_response = false;
        return ret;
    }

    if (job.operation == HOST_MOTOR_JOB_STOP_ALL ||
        (job.axis == 4U && (job.operation == HOST_MOTOR_JOB_STOP ||
                           job.operation == HOST_MOTOR_JOB_DISABLE))) {
        ++service->safety_generation;
        if (job.operation != HOST_MOTOR_JOB_DISABLE) {
            job.dc_stop_preexecuted = true;
            job.dc_stop_result = service->dispatch.dc != NULL
                ? dc_motor_stop(service->dispatch.dc) : MOTOR_ERR_NOT_CONFIGURED;
        } else if (service->dispatch.dc != NULL) {
            (void)dc_motor_disable(service->dispatch.dc);
        }
    } else if (job.operation == HOST_MOTOR_JOB_STOP || job.operation == HOST_MOTOR_JOB_DISABLE) {
        ++service->safety_generation;
    }
    if (!host_motor_job_operation_is_safety(job.operation) && service->dispatch.dc != NULL) {
        job.safety_generation_valid = true;
        job.safety_generation = dc_motor_generation(service->dispatch.dc);
    }
    if (host_motor_job_operation_is_safety(job.operation)) {
        cancel_durable_motion(service, HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    }
    if (HOST_SERVICE_MOTION_JOURNAL_ENABLED &&
        motion_requires_commit(request->command) &&
        (service->storage_worker != NULL ||
         service->require_motion_storage))
        return stage_durable_motion(service, request, &job, false, now_ms);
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
        for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
            uint8_t bit = (uint8_t)(1U << axis);

            service->watchdog_stop_results[axis] = axis == 3U && job->dc_stop_preexecuted ? job->dc_stop_result : motor_result;
            if (service->watchdog_stop_results[axis] != MOTOR_OK && service->watchdog_stop_attempts[axis] <
                HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS) {
                service->watchdog_stop_retry_mask |= bit;
            } else {
                service->watchdog_stop_retry_mask &= (uint8_t)~bit;
            }
        }
    } else if (job->operation == HOST_MOTOR_JOB_STOP &&
               job->axis >= 1U && job->axis <= HOST_DISPATCH_LOGICAL_AXIS_COUNT) {
        axis = (uint8_t)(job->axis - 1U);
        service->watchdog_stop_results[axis] = motor_result;
        service->watchdog_stop_retry_mask &=
            (uint8_t)~(uint8_t)(1U << axis);
    }
    service->watchdog_stop_retry_after_ms =
        now_ms + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS;
    remember_error(service, port_error);
}

static int capture_aux_diagnostics(struct host_service *service,
                                    uint32_t now_ms)
{
    struct aux_io_status aux_status;
    struct diagnostics_aux_io_state snapshot;
    int ret;

    if (service == NULL || service->diagnostic_service.diagnostics == NULL ||
        service->aux_service.io == NULL) {
        return HOST_SERVICE_OK;
    }

    ret = aux_io_get_status(service->aux_service.io, now_ms, &aux_status);
    if (ret != AUX_IO_OK) {
        return ret;
    }

    memset(&snapshot, 0, sizeof(snapshot));
    if (aux_status.requested_motion == AUX_IO_MOTION_FORWARD) {
        snapshot.input_bits |= DIAGNOSTICS_AUX_INPUT_FORWARD;
    } else if (aux_status.requested_motion == AUX_IO_MOTION_REVERSE) {
        snapshot.input_bits |= DIAGNOSTICS_AUX_INPUT_REVERSE;
    }
    if (aux_status.state == AUX_IO_STATE_DEAD_TIME) {
        snapshot.input_bits |= DIAGNOSTICS_AUX_INPUT_DEAD_TIME;
    }
    if (aux_status.q0_0_level) {
        snapshot.output_bits |= DIAGNOSTICS_AUX_OUTPUT_Q0_0;
    }
    if (aux_status.q0_1_level) {
        snapshot.output_bits |= DIAGNOSTICS_AUX_OUTPUT_Q0_1;
    }
    if (aux_status.camera_light_on) {
        snapshot.output_bits |= DIAGNOSTICS_AUX_OUTPUT_CAMERA_LIGHT;
    }
    if (aux_status.last_error != AUX_IO_OK) {
        snapshot.fault_bits |= DIAGNOSTICS_AUX_FAULT_LAST_ERROR;
    }
    if (aux_status.q0_0_gpio == AUX_IO_GPIO_UNCONFIGURED) {
        snapshot.fault_bits |= DIAGNOSTICS_AUX_FAULT_Q0_0_UNCONFIGURED;
    }
    if (aux_status.q0_1_gpio == AUX_IO_GPIO_UNCONFIGURED) {
        snapshot.fault_bits |= DIAGNOSTICS_AUX_FAULT_Q0_1_UNCONFIGURED;
    }
    if (aux_status.camera_light_gpio == AUX_IO_GPIO_UNCONFIGURED) {
        snapshot.fault_bits |= DIAGNOSTICS_AUX_FAULT_CAMERA_LIGHT_UNCONFIGURED;
    }

    ret = diagnostics_update_aux_io(service->diagnostic_service.diagnostics,
                                    &snapshot);
    return ret == DIAGNOSTICS_OK ? HOST_SERVICE_OK : ret;
}

/*
 * Host communication loss is a separate safety domain from the RS485 STOP_ALL:
 * auxiliary Q0.0/Q0.1 outputs must be disabled even if the motor Job port is
 * busy, while the camera light remains untouched.  The two latches make this
 * operation idempotent and allow a transient storage/GPIO failure to retry on
 * the next service pass without duplicating the event after success.
 */
static int prepare_watchdog_safety(struct host_service *service,
                                   uint32_t now_ms)
{
    int first_error = HOST_SERVICE_OK;
    int ret;

    if (service == NULL ||
        !host_watchdog_is_latched(&service->watchdog)) {
        return HOST_SERVICE_OK;
    }

    if (!service->watchdog_dc_safety_applied &&
        !service->watchdog_diagnostic_pending) {
        /* A completed watchdog cycle must not suppress the next one. */
        service->watchdog_diagnostic_recorded = false;
    }

    if (!service->watchdog_dc_safety_applied) {
        ++service->safety_generation;
        cancel_durable_motion(service, HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED);
        service->watchdog_dc_stop_result = service->dispatch.dc != NULL
            ? dc_motor_latch_watchdog(service->dispatch.dc) : MOTOR_ERR_NOT_CONFIGURED;
        service->watchdog_dc_safety_applied = true;
    }

    if (service->aux_service.io != NULL &&
        !service->watchdog_aux_safety_applied) {
        ret = aux_io_set_motion_request(service->aux_service.io, false, false,
                                        now_ms);
        if (ret == AUX_IO_OK) {
            ret = aux_io_update(service->aux_service.io, now_ms);
        }
        if (ret == AUX_IO_OK) {
            service->watchdog_aux_safety_applied = true;
        } else if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    return first_error;
}

static bool fault_event_slots_empty(const struct host_service *service)
{
    size_t index;

    for (index = 0U; index < HOST_SERVICE_FAULT_EVENT_CAPACITY; ++index) {
        if (service->fault_event_slots[index].pending) {
            return false;
        }
    }
    return true;
}

static bool fault_event_already_queued(const struct host_service *service,
                                       uint8_t type,
                                       uint8_t axis)
{
    size_t index;

    for (index = 0U; index < HOST_SERVICE_FAULT_EVENT_CAPACITY; ++index) {
        const struct host_service_diagnostic_event_slot *slot =
            &service->fault_event_slots[index];
        if (slot->pending && slot->event.type == type &&
            slot->event.axis == axis &&
            slot->generation == service->fault_generation) {
            return true;
        }
    }
    return false;
}

static int queue_fault_event(struct host_service *service,
                             uint8_t type,
                             uint8_t axis,
                             uint32_t code,
                             int32_t detail,
                             uint32_t now_ms)
{
    size_t index;

    if (service == NULL) {
        return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    }
    if (fault_event_already_queued(service, type, axis)) {
        return DIAGNOSTICS_OK;
    }
    for (index = 0U; index < HOST_SERVICE_FAULT_EVENT_CAPACITY; ++index) {
        struct host_service_diagnostic_event_slot *slot =
            &service->fault_event_slots[index];
        if (slot->pending) {
            continue;
        }
        memset(slot, 0, sizeof(*slot));
        slot->pending = true;
        slot->event.timestamp_ms = now_ms;
        slot->event.type = type;
        slot->event.axis = axis;
        slot->event.code = code;
        slot->event.detail = detail;
        slot->token = storage_token(service);
        slot->generation = service->fault_generation;
        return DIAGNOSTICS_OK;
    }
    return DIAGNOSTICS_ERR_QUEUE_FULL;
}

static int finalize_fault_events(struct host_service *service,
                                 uint32_t now_ms)
{
    uint8_t axis;
    int ret;

    if (service == NULL || !service->fault_stop_attempted ||
        service->pending_watchdog_valid || service->fault_stop_retry_mask != 0U ||
        service->fault_events_ready) {
        return HOST_SERVICE_OK;
    }

    ret = diagnostics_prefault_freeze(&service->prefault_history);
    if (ret != DIAGNOSTICS_PREFAULT_OK &&
        ret != DIAGNOSTICS_PREFAULT_ERR_FROZEN) {
        return ret;
    }
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        uint8_t bit = (uint8_t)(1U << axis);
        if ((service->fault_axis_mask & bit) != 0U) {
            ret = queue_fault_event(service, DIAGNOSTICS_EVENT_FAULT,
                                    (uint8_t)(axis + 1U),
                                    service->fault_codes[axis],
                                    service->fault_stop_results[axis], now_ms);
            if (ret != DIAGNOSTICS_OK) {
                return ret;
            }
        }
        if (service->fault_stop_results[axis] != MOTOR_OK) {
            ret = queue_fault_event(service, DIAGNOSTICS_EVENT_STOP_FAILURE,
                                    (uint8_t)(axis + 1U),
                                    (uint32_t)service->fault_stop_results[axis],
                                    service->fault_stop_attempts[axis], now_ms);
            if (ret != DIAGNOSTICS_OK) {
                return ret;
            }
        }
    }
    service->fault_events_ready = true;
    return HOST_SERVICE_OK;
}

static int poll_fault_events(struct host_service *service, uint32_t now_ms)
{
    size_t index;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL || !service->fault_incident_active) {
        return HOST_SERVICE_OK;
    }
    for (index = 0U; index < HOST_SERVICE_FAULT_EVENT_CAPACITY; ++index) {
        struct host_service_diagnostic_event_slot *slot =
            &service->fault_event_slots[index];
        struct diagnostics_worker_completion completion;
        int ret;

        if (!slot->pending) {
            continue;
        }
        if (slot->submitted) {
            if (service->diagnostic_service.worker == NULL) {
                continue;
            }
            ret = diagnostics_worker_poll_token(
                service->diagnostic_service.worker, slot->token,
                slot->generation, &completion);
            if (ret == DIAGNOSTICS_ERR_NOT_FOUND) {
                continue;
            }
            if (ret != DIAGNOSTICS_OK) {
                slot->submitted = false;
                slot->last_error = ret;
                slot->retry_after_ms = now_ms +
                    DIAGNOSTICS_WORKER_RETRY_INITIAL_MS;
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
                continue;
            }
            slot->submitted = false;
            if (completion.status == DIAGNOSTICS_OK) {
                slot->pending = false;
                slot->last_error = DIAGNOSTICS_OK;
            } else {
                slot->last_error = completion.status;
                slot->retry_after_ms = now_ms +
                    DIAGNOSTICS_WORKER_RETRY_INITIAL_MS;
                if (first_error == HOST_SERVICE_OK) {
                    first_error = completion.status;
                }
            }
        }
        if (slot->pending && !slot->submitted &&
            service->diagnostic_service.worker != NULL &&
            time_reached(now_ms, slot->retry_after_ms)) {
            ret = diagnostics_worker_submit_event(
                service->diagnostic_service.worker, &slot->event,
                slot->token, slot->generation);
            if (ret == DIAGNOSTICS_OK) {
                slot->submitted = true;
                slot->last_error = DIAGNOSTICS_OK;
            } else {
                slot->last_error = ret;
                slot->retry_after_ms = now_ms +
                    DIAGNOSTICS_WORKER_RETRY_INITIAL_MS;
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
            }
        }
    }
    if (service->fault_events_ready && fault_event_slots_empty(service)) {
        service->fault_incident_active = false;
        service->fault_events_ready = false;
        service->fault_axis_mask = 0U;
        service->fault_stop_attempted = false;
        service->fault_stop_retry_mask = 0U;
    }
    return first_error;
}

static void observe_axis_fault(struct host_service *service,
                               uint8_t axis,
                               bool fault,
                               uint32_t fault_code)
{
    uint8_t index;
    uint8_t bit;

    if (service == NULL || axis < 1U ||
        axis > HOST_DISPATCH_LOGICAL_AXIS_COUNT) {
        return;
    }
    index = (uint8_t)(axis - 1U);
    if (!fault) {
        service->fault_latched_codes[index] = 0U;
        return;
    }
    if (fault_code == 0U) {
        fault_code = HOST_SERVICE_FAULT_CODE_STATE;
    }
    if (service->fault_events_ready) {
        return;
    }
    if (service->fault_latched_codes[index] == fault_code) {
        return;
    }
    service->fault_latched_codes[index] = fault_code;
    if (!service->fault_incident_active) {
        uint8_t reset_axis;
        service->fault_incident_active = true;
        service->fault_stop_attempted = false;
        service->fault_events_ready = false;
        service->fault_axis_mask = 0U;
        service->fault_stop_retry_mask = 0U;
        service->fault_stop_retry_after_ms = 0U;
        service->fault_generation = ++service->safety_generation;
        for (reset_axis = 0U;
             reset_axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++reset_axis) {
            service->fault_stop_attempts[reset_axis] = 0U;
            service->fault_codes[reset_axis] = 0U;
            service->fault_stop_results[reset_axis] = MOTOR_OK;
        }
    }
    bit = (uint8_t)(1U << index);
    if ((service->fault_axis_mask & bit) == 0U) {
        service->fault_axis_mask |= bit;
        service->fault_codes[index] = fault_code;
    }
}

static void fault_stop_mark_port_failure(struct host_service *service,
                                         const struct host_motor_job *job,
                                         int port_error,
                                         uint32_t now_ms)
{
    uint8_t axis;
    int motor_result;

    if (service == NULL || job == NULL) {
        return;
    }
    motor_result = protocol_result_to_motor_result(
        port_error_to_protocol_result(port_error));
    if (job->operation == HOST_MOTOR_JOB_STOP_ALL) {
        for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
            uint8_t bit = (uint8_t)(1U << axis);
            service->fault_stop_results[axis] =
                axis == 3U && job->dc_stop_preexecuted
                    ? job->dc_stop_result : motor_result;
            if (service->fault_stop_results[axis] != MOTOR_OK &&
                service->fault_stop_attempts[axis] <
                    HOST_SERVICE_FAULT_STOP_MAX_ATTEMPTS) {
                service->fault_stop_retry_mask |= bit;
            }
        }
    } else if (job->operation == HOST_MOTOR_JOB_STOP &&
               job->axis >= 1U &&
               job->axis <= HOST_DISPATCH_LOGICAL_AXIS_COUNT) {
        axis = (uint8_t)(job->axis - 1U);
        service->fault_stop_results[axis] =
            axis == 3U && job->dc_stop_preexecuted
                ? job->dc_stop_result : motor_result;
        if (service->fault_stop_results[axis] != MOTOR_OK &&
            service->fault_stop_attempts[axis] <
                HOST_SERVICE_FAULT_STOP_MAX_ATTEMPTS) {
            service->fault_stop_retry_mask |= (uint8_t)(1U << axis);
        }
    }
    service->fault_stop_retry_after_ms =
        now_ms + HOST_SERVICE_FAULT_STOP_RETRY_DELAY_MS;
    remember_error(service, port_error);
}

static int complete_fault_stop_completion(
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
    if (service->pending_watchdog_generation != service->fault_generation) {
        return HOST_SERVICE_OK;
    }
    if (job->operation == HOST_MOTOR_JOB_STOP_ALL) {
        for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
            uint8_t bit = (uint8_t)(1U << axis);
            int result = completion->stop_results[axis];
            service->fault_stop_results[axis] = result;
            if (result != MOTOR_OK) {
                first_error = result;
            }
            if (result != MOTOR_OK && service->fault_stop_attempts[axis] <
                HOST_SERVICE_FAULT_STOP_MAX_ATTEMPTS) {
                service->fault_stop_retry_mask |= bit;
            } else {
                service->fault_stop_retry_mask &= (uint8_t)~bit;
            }
        }
    } else if (job->operation == HOST_MOTOR_JOB_STOP && job->axis >= 1U &&
               job->axis <= HOST_DISPATCH_LOGICAL_AXIS_COUNT) {
        axis = (uint8_t)(job->axis - 1U);
        service->fault_stop_results[axis] = completion->motor_result;
        service->fault_stop_retry_mask &= (uint8_t)~(uint8_t)(1U << axis);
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
    if (service->fault_stop_retry_mask != 0U) {
        service->fault_stop_retry_after_ms =
            now_ms + HOST_SERVICE_FAULT_STOP_RETRY_DELAY_MS;
    }
    if (first_error != HOST_SERVICE_OK) {
        remember_error(service, first_error);
    }
    return finalize_fault_events(service, now_ms);
}

static int perform_fault_safety_stop(struct host_service *service,
                                     uint32_t now_ms)
{
    struct host_motor_job job;
    int ret;

    if (service == NULL || !service->fault_incident_active ||
        service->fault_events_ready) {
        return HOST_SERVICE_OK;
    }
    if (service->pending_watchdog_valid) {
        return HOST_SERVICE_OK;
    }
    if (host_watchdog_is_latched(&service->watchdog)) {
        if (service->watchdog_stop_attempted &&
            service->watchdog_stop_retry_mask == 0U) {
            uint8_t axis;
            service->fault_stop_attempted = true;
            for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
                service->fault_stop_results[axis] =
                    service->watchdog_stop_results[axis];
                service->fault_stop_attempts[axis] =
                    service->watchdog_stop_attempts[axis];
            }
            return finalize_fault_events(service, now_ms);
        }
        return HOST_SERVICE_OK;
    }
    if (service->pending_internal_safety_kind != HOST_INTERNAL_SAFETY_NONE) {
        return HOST_SERVICE_OK;
    }

    host_motor_job_init(&job);
    job.valid = true;
    job.response_required = false;
    job.source = HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY;
    job.response_kind = HOST_MOTOR_JOB_RESPONSE_NONE;
    job.command = HOST_PROTOCOL_CMD_STOP;
    if (!service->fault_stop_attempted) {
        job.operation = HOST_MOTOR_JOB_STOP_ALL;
        job.command = HOST_PROTOCOL_CMD_STOP_ALL;
        job.axis = HOST_DISPATCH_BROADCAST_AXIS;
        job.dc_stop_preexecuted = true;
        job.dc_stop_result = service->dispatch.dc != NULL
            ? dc_motor_stop(service->dispatch.dc) : MOTOR_ERR_NOT_CONFIGURED;
        service->fault_stop_attempted = true;
        for (uint8_t axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
            if (service->fault_stop_attempts[axis] < UINT8_MAX) {
                ++service->fault_stop_attempts[axis];
            }
        }
        ret = submit_job_through_port(service, &job,
                                      &service->pending_watchdog,
                                      &service->pending_watchdog_valid);
        if (ret == HOST_MOTOR_PORT_OK) {
            service->pending_internal_safety_kind = HOST_INTERNAL_SAFETY_FAULT;
            service->pending_watchdog_generation = service->fault_generation;
            return HOST_SERVICE_OK;
        }
        fault_stop_mark_port_failure(service, &job, ret, now_ms);
        return finalize_fault_events(service, now_ms);
    }
    if (service->fault_stop_retry_mask == 0U) {
        return finalize_fault_events(service, now_ms);
    }
    if (!time_reached(now_ms, service->fault_stop_retry_after_ms)) {
        return HOST_SERVICE_OK;
    }
    for (uint8_t axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        uint8_t bit = (uint8_t)(1U << axis);
        if ((service->fault_stop_retry_mask & bit) == 0U) {
            continue;
        }
        job.operation = HOST_MOTOR_JOB_STOP;
        job.axis = (uint8_t)(axis + 1U);
        if (job.axis == 4U) {
            job.dc_stop_preexecuted = true;
            job.dc_stop_result = service->dispatch.dc != NULL
                ? dc_motor_stop(service->dispatch.dc) : MOTOR_ERR_NOT_CONFIGURED;
        }
        service->fault_stop_retry_mask &= (uint8_t)~bit;
        if (service->fault_stop_attempts[axis] < UINT8_MAX) {
            ++service->fault_stop_attempts[axis];
        }
        service->fault_stop_retry_after_ms =
            now_ms + HOST_SERVICE_FAULT_STOP_RETRY_DELAY_MS;
        ret = submit_job_through_port(service, &job,
                                      &service->pending_watchdog,
                                      &service->pending_watchdog_valid);
        if (ret == HOST_MOTOR_PORT_OK) {
            service->pending_internal_safety_kind = HOST_INTERNAL_SAFETY_FAULT;
            service->pending_watchdog_generation = service->fault_generation;
            return HOST_SERVICE_OK;
        }
        fault_stop_mark_port_failure(service, &job, ret, now_ms);
        return finalize_fault_events(service, now_ms);
    }
    return finalize_fault_events(service, now_ms);
}

static uint32_t diagnostic_event_retry_delay_ms(uint8_t retries)
{
    uint32_t delay = DIAGNOSTICS_WORKER_RETRY_INITIAL_MS;
    uint8_t shifts = retries > 0U ? (uint8_t)(retries - 1U) : 0U;

    while (shifts != 0U && delay < HOST_SERVICE_DIAGNOSTIC_EVENT_RETRY_MAX_MS) {
        if (delay > HOST_SERVICE_DIAGNOSTIC_EVENT_RETRY_MAX_MS / 2U) {
            delay = HOST_SERVICE_DIAGNOSTIC_EVENT_RETRY_MAX_MS;
            break;
        }
        delay *= 2U;
        --shifts;
    }
    return delay;
}

/*
 * The watchdog event is a durable record, not merely a queue notification.
 * Keep it pending until StorageTask returns a successful completion.  The
 * worker itself retains retryable NOR failures; this layer retains queue or
 * non-retryable failures and retries them with a bounded delay.
 */
static int poll_watchdog_diagnostic(struct host_service *service,
                                    uint32_t now_ms)
{    struct diagnostics_worker_completion completion;
    int ret;

    if (service == NULL || !service->watchdog_diagnostic_pending ||
        !service->watchdog_diagnostic_submitted ||
        service->diagnostic_service.worker == NULL) {
        return HOST_SERVICE_OK;
    }

    ret = diagnostics_worker_poll_token(
        service->diagnostic_service.worker,
        service->watchdog_diagnostic_token,
        service->watchdog_diagnostic_generation,
        &completion);
    if (ret == DIAGNOSTICS_ERR_NOT_FOUND) {
        return HOST_SERVICE_OK;
    }
    if (ret != DIAGNOSTICS_OK) {
        service->watchdog_diagnostic_last_error = ret;
        service->watchdog_diagnostic_retry_after_ms =
            now_ms + DIAGNOSTICS_WORKER_RETRY_INITIAL_MS;
        return ret;
    }

    service->watchdog_diagnostic_submitted = false;
    if (completion.status == DIAGNOSTICS_OK) {
        service->watchdog_diagnostic_pending = false;
        service->watchdog_diagnostic_recorded = true;
        service->watchdog_diagnostic_last_error = DIAGNOSTICS_OK;
        return HOST_SERVICE_OK;
    }

    service->watchdog_diagnostic_last_error = completion.status;
    if (service->watchdog_diagnostic_retries < UINT8_MAX) {
        ++service->watchdog_diagnostic_retries;
    }
    if (service->watchdog_diagnostic_retries >=
        HOST_SERVICE_DIAGNOSTIC_EVENT_MAX_RETRIES) {
        /* A permanently failing journal write must not occupy the worker
         * forever: give up so motion journal writes can run. */
        service->watchdog_diagnostic_pending = false;
        service->watchdog_diagnostic_recorded = false;
        remember_error(service, completion.status);
        return HOST_SERVICE_OK;
    }
    service->watchdog_diagnostic_retry_after_ms =
        now_ms + diagnostic_event_retry_delay_ms(
                     service->watchdog_diagnostic_retries);
    return completion.status;
}

static int submit_watchdog_diagnostic_if_safe(struct host_service *service,
                                              uint32_t now_ms)
{
    bool diagnostic_pending;
    int ret;

    if (service == NULL) {
        return HOST_SERVICE_OK;
    }

    diagnostic_pending = service->watchdog_diagnostic_pending;
    if (service->watchdog_diagnostic_submitted ||
        service->diagnostic_service.diagnostics == NULL ||
        service->watchdog_diagnostic_recorded ||
        !time_reached(now_ms, service->watchdog_diagnostic_retry_after_ms)) {
        return HOST_SERVICE_OK;
    }

    /* An already-frozen event is independent of the watchdog latch. */
    if (!diagnostic_pending &&
        (!host_watchdog_is_latched(&service->watchdog) ||
         !service->watchdog_stop_attempted ||
         service->pending_watchdog_valid ||
         service->watchdog_stop_retry_mask != 0U)) {
        return HOST_SERVICE_OK;
    }

    if (!service->watchdog_diagnostic_pending) {
        /* Once this latch episode exhausted its retry budget, do not freeze
         * a fresh copy on every service pass: that would recreate the storm.
         * reset_watchdog_stop_results() clears the budget on CLEAR. */
        if (service->watchdog_diagnostic_retries >=
            HOST_SERVICE_DIAGNOSTIC_EVENT_MAX_RETRIES) {
            return HOST_SERVICE_OK;
        }
        ret = capture_aux_diagnostics(service, now_ms);
        if (ret != HOST_SERVICE_OK) {
            remember_error(service, ret);
        }
        memset(&service->watchdog_diagnostic_event, 0,
               sizeof(service->watchdog_diagnostic_event));
        service->watchdog_diagnostic_event.timestamp_ms = now_ms;
        service->watchdog_diagnostic_event.type =
            DIAGNOSTICS_EVENT_HOST_DISCONNECT;
        service->watchdog_diagnostic_event.axis = DIAGNOSTICS_AXIS_NONE;
        service->watchdog_diagnostic_event.detail =
            service->aux_service.io != NULL
                ? service->aux_service.io->last_error : 0;
        service->watchdog_diagnostic_token = storage_token(service);
        service->watchdog_diagnostic_generation = service->safety_generation;
        service->watchdog_diagnostic_pending = true;
        service->watchdog_diagnostic_submitted = false;
    }

    /* 快照必须先冻结在 HostService 中；worker 尚未挂接时等待后续装配。 */
    if (service->diagnostic_service.worker == NULL) {
        return HOST_SERVICE_OK;
    }

    ret = diagnostics_worker_submit_event(
        service->diagnostic_service.worker,
        &service->watchdog_diagnostic_event,
        service->watchdog_diagnostic_token,
        service->watchdog_diagnostic_generation);
    if (ret == DIAGNOSTICS_OK) {
        service->watchdog_diagnostic_submitted = true;
        service->watchdog_diagnostic_last_error = DIAGNOSTICS_OK;
        return HOST_SERVICE_OK;
    }

    service->watchdog_diagnostic_last_error = ret;
    if (service->watchdog_diagnostic_retries < UINT8_MAX) {
        ++service->watchdog_diagnostic_retries;
    }
    if (service->watchdog_diagnostic_retries >=
        HOST_SERVICE_DIAGNOSTIC_EVENT_MAX_RETRIES) {
        service->watchdog_diagnostic_pending = false;
        service->watchdog_diagnostic_recorded = false;
        remember_error(service, ret);
        return HOST_SERVICE_OK;
    }
    service->watchdog_diagnostic_retry_after_ms =
        now_ms + diagnostic_event_retry_delay_ms(
                     service->watchdog_diagnostic_retries);
    return ret;
}

static int retry_pending_watchdog_diagnostic(struct host_service *service,
                                             uint32_t now_ms)
{
    if (service == NULL || !service->watchdog_diagnostic_pending ||
        service->watchdog_diagnostic_submitted) {
        return HOST_SERVICE_OK;
    }
    return submit_watchdog_diagnostic_if_safe(service, now_ms);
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
    if (!host_watchdog_is_latched(&service->watchdog)) {
        return HOST_SERVICE_OK;
    }

    ret = prepare_watchdog_safety(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
    }
    if (service->pending_watchdog_valid) {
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
        job.dc_stop_preexecuted = true;
        job.dc_stop_result = service->watchdog_dc_stop_result;

        /* 计数在提交前推进：提交失败同样是一次真实保护尝试。 */
        service->watchdog_stop_attempted = true;
        for (uint8_t axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
            if (service->watchdog_stop_attempts[axis] < UINT8_MAX) {
                ++service->watchdog_stop_attempts[axis];
            }
        }
        ret = submit_job_through_port(service, &job,
                                      &service->pending_watchdog,
                                      &service->pending_watchdog_valid);
        if (ret == HOST_MOTOR_PORT_OK) {
            service->pending_internal_safety_kind =
                HOST_INTERNAL_SAFETY_WATCHDOG;
            service->pending_watchdog_generation =
                service->watchdog_generation;
            return HOST_SERVICE_OK;
        }

        watchdog_stop_mark_port_failure(service, &job, ret, now_ms);
        return ret;
    }

    if (service->watchdog_stop_retry_mask == 0U) {
        /* STOP_ALL 已完成且没有失败轴：此刻才允许提交持久化诊断。 */
        return submit_watchdog_diagnostic_if_safe(service, now_ms);
    }
    if (!time_reached(now_ms, service->watchdog_stop_retry_after_ms)) {
        return HOST_SERVICE_OK;
    }

    for (uint8_t axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        uint8_t bit = (uint8_t)(1U << axis);

        if ((service->watchdog_stop_retry_mask & bit) == 0U) {
            continue;
        }

        job.operation = HOST_MOTOR_JOB_STOP;
        job.axis = (uint8_t)(axis + 1U);
        if (job.axis == 4U) {
            job.dc_stop_preexecuted = true;
            job.dc_stop_result = service->dispatch.dc != NULL
                ? dc_motor_stop(service->dispatch.dc) : MOTOR_ERR_NOT_CONFIGURED;
        }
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
            service->pending_internal_safety_kind =
                HOST_INTERNAL_SAFETY_WATCHDOG;
            service->pending_watchdog_generation =
                service->watchdog_generation;
            return HOST_SERVICE_OK;
        }

        watchdog_stop_mark_port_failure(service, &job, ret, now_ms);
        return ret;
    }

    return submit_watchdog_diagnostic_if_safe(service, now_ms);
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
    struct host_transport_rx_event event;
    uint32_t received_at_ms;

    if (service == NULL) {
        return false;
    }

    /* 两条主机链路任一条的队首有 timely heartbeat 即可延长租约。 */
    if (host_transport_peek_rx_event(&service->transport, 0U, &event) ==
            HOST_TRANSPORT_OK &&
        rx_event_is_heartbeat(&event)) {
        received_at_ms = rx_event_time(&event, now_ms);
        return host_watchdog_lease_active_at(&service->watchdog, received_at_ms);
    }
    if (service->transport2.initialized &&
        host_transport_peek_rx_event(&service->transport2, 0U, &event) ==
            HOST_TRANSPORT_OK &&
        rx_event_is_heartbeat(&event)) {
        received_at_ms = rx_event_time(&event, now_ms);
        return host_watchdog_lease_active_at(&service->watchdog, received_at_ms);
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
                                 uint32_t now_ms,
                                 bool emit_frame)
{
    struct host_protocol_frame request;
    struct host_motor_job job;
    struct host_motor_completion completion;
    struct host_motor_job *pending_job;
    bool *pending_valid;
    bool needs_execution = false;
    int ret;

    if (axis == HOST_DISPATCH_LOGICAL_AXIS_COUNT) {
        host_motor_job_init(&job);
        job.valid = true;
        job.operation = HOST_MOTOR_JOB_GET_STATUS;
        job.command = HOST_PROTOCOL_CMD_GET_STATUS;
        job.axis = axis;
        job.source = HOST_MOTOR_JOB_SOURCE_STATUS;
        job.response_kind = HOST_MOTOR_JOB_RESPONSE_STATUS;
        job.response_required = emit_frame;
        (void)host_motor_job_execute_with_dc(&job, service->dispatch.axes,
                                            service->dispatch.dc, &completion);
        return complete_status_completion_internal(service, &completion, now_ms,
                                                   emit_frame);
    }
    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 0U,
                             HOST_PROTOCOL_CMD_GET_STATUS, axis);
    ret = host_dispatch_prepare(&service->dispatch, &request, now_ms, &job,
                                &completion, &needs_execution);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }

    set_job_response_metadata(&job, &completion,
                             HOST_MOTOR_JOB_SOURCE_STATUS,
                              HOST_MOTOR_JOB_RESPONSE_STATUS, emit_frame);

    if (!needs_execution) {
        capture_watchdog_snapshot(service, &completion);
        /* 统一状态完成路径，确保失败时也有固定状态块。 */
        return complete_status_completion_internal(service, &completion, now_ms,
                                                   emit_frame);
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
        return complete_status_completion_internal(service, &completion, now_ms,
                                                   emit_frame);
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
    host_aux_service_init(&service->aux_service, NULL);
    host_diagnostic_service_init(&service->diagnostic_service, NULL);
    service->next_diagnostic_sequence = UINT16_C(0x8000);

    ret = host_transport_init(&service->transport);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    /* 第二条主机链路（USART2）默认未绑定；由运行时按需 init 后广播响应/状态。 */
    ret = host_transport_init(&service->transport2);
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
    diagnostics_prefault_init(&service->prefault_history);
    service->next_prefault_sample_ms = now_ms;
    service->next_prefault_status_ms = now_ms;
    service->next_status_sequence = 0U;
    reset_watchdog_stop_results(service);
    service->last_error = HOST_SERVICE_OK;
    service->initialized = true;
    return HOST_SERVICE_OK;
}

int host_service_attach_storage_worker(struct host_service *service,
                                       struct diagnostics_worker *worker, bool require_motion_storage)
{
    if (service == NULL || !service->initialized) return HOST_SERVICE_ERR_NOT_INITIALIZED;
    service->storage_worker = worker;
    service->require_motion_storage = require_motion_storage;
    host_diagnostic_service_bind_worker(&service->diagnostic_service, worker);
    return HOST_SERVICE_OK;
}

int host_service_attach_dc_motor(struct host_service *service, struct dc_motor *dc)
{
    if (service == NULL || !service->initialized) return HOST_SERVICE_ERR_NOT_INITIALIZED;
    service->dispatch.dc = dc;
    return HOST_SERVICE_OK;
}

int host_service_attach_aux_io(struct host_service *service,
                               struct aux_io *io)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    host_aux_service_init(&service->aux_service, io);
    return HOST_SERVICE_OK;
}

int host_service_attach_diagnostics(struct host_service *service,
                                    struct diagnostics *diagnostics)
{
    struct diagnostics_worker *worker;

    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    /* Storage worker may be attached before the diagnostics adapter.  Preserve
     * that owner pointer across host_diagnostic_service_init(), which resets
     * the adapter state, then bind it against the newly supplied diagnostics. */
    worker = service->storage_worker;
    host_diagnostic_service_init(&service->diagnostic_service, diagnostics);
    if (worker != NULL) {
        host_diagnostic_service_bind_worker(&service->diagnostic_service, worker);
    }
    if (service->valid_heartbeat_seen) {
        host_diagnostic_service_note_valid_heartbeat(
            &service->diagnostic_service);
    }
    return HOST_SERVICE_OK;
}

int host_service_set_task_health(struct host_service *service,
                                 uint32_t task_health)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    service->prefault_task_health = task_health;
    return HOST_SERVICE_OK;
}

int host_service_freeze_prefault(struct host_service *service)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return diagnostics_prefault_freeze(&service->prefault_history);
}

int host_service_read_prefault_snapshot(
    const struct host_service *service,
    struct diagnostics_prefault_sample *out,
    size_t capacity,
    size_t *out_count)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return diagnostics_prefault_read_snapshot(&service->prefault_history,
                                              out, capacity, out_count);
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

/* 第二条主机链路（USART2）的字节流入口；语义与 feed_rx 一致。 */
int host_service_feed_rx2(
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

    ret = host_transport_feed_rx(&service->transport2, data, length);
    if (ret != HOST_TRANSPORT_OK) {
        remember_error(service, ret);
    }
    return ret;
}

/* 第二条主机链路（USART2）带接收时刻的字节流入口。 */
int host_service_feed_rx_at2(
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

    ret = host_transport_feed_rx_at(&service->transport2, data, length,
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

    for (axis = 1U; axis <= HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        int ret = publish_status_frame(service, axis, now_ms, true);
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

/* 安全 Job（STOP/STOP_ALL）挂起时，状态轮询应让出总线，避免安全写入被
 * 长时间排队。端口实现不支持该查询时按「无挂起」处理。 */
static bool host_service_safety_job_pending(const struct host_service *service)
{
    bool pending = false;

    if (service == NULL || service->job_port == NULL) {
        return false;
    }
    (void)host_motor_job_port_has_pending_safety(service->job_port, &pending);
    return pending;
}

/* Refresh diagnostic snapshots at 100 ms without adding protocol status frames.
 * The regular host status report remains on its existing 500 ms cadence. */
static int poll_prefault_status(struct host_service *service, uint32_t now_ms)
{
    uint8_t axis;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL || service->diagnostic_service.diagnostics == NULL ||
        !time_reached(now_ms, service->next_prefault_status_ms)) {
        return HOST_SERVICE_OK;
    }
    /* 安全操作优先：挂起时不采样，且不推进定时，安全 Job 结束后尽快补采。 */
    if (host_service_safety_job_pending(service)) {
        return HOST_SERVICE_OK;
    }

    service->next_prefault_status_ms =
        now_ms + HOST_SERVICE_PREFAULT_STATUS_PERIOD_MS;
    for (axis = 1U; axis <= HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        int ret = publish_status_frame(service, axis, now_ms, false);
        if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        }
        ret = drain_completions(service, now_ms, &first_error);
        if (ret != HOST_SERVICE_OK && ret != HOST_SERVICE_STATUS_DROPPED) {
            remember_error(service, ret);
        }
    }
    return first_error;
}

void host_service_set_watchdog_keepalive(struct host_service *service,
                                        bool enabled)
{
    if (service == NULL) {
        return;
    }
    service->watchdog_keepalive = enabled;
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

    /*
     * 演示/台架模式下没有上位机发心跳：这里由固件自己维持租约，
     * 避免通信看门狗锁存后下发内部 STOP_ALL 把演示动作打断。
     * 生产模式下该标志为 false，行为完全不变。
     */
    if (service->watchdog_keepalive) {
        (void)host_watchdog_on_valid_heartbeat(&service->watchdog, now_ms);
    }

    ret = poll_watchdog_diagnostic(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        first_error = ret;
    }

    ret = retry_pending_watchdog_diagnostic(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    if (service->aux_service.io != NULL) {
        ret = aux_io_update(service->aux_service.io, now_ms);
        if (ret != AUX_IO_OK) {
            remember_error(service, ret);
            first_error = ret;
        }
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

    ret = perform_fault_safety_stop(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }
    ret = poll_fault_events(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    ret = poll_watchdog_diagnostic(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    {
        struct host_protocol_frame stored_response;
        bool has_stored_response = false;
        ret = host_diagnostic_service_poll_persistence(&service->diagnostic_service, &stored_response, &has_stored_response);
        if (ret == HOST_PROTOCOL_OK && has_stored_response) (void)enqueue_response(service, &stored_response);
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

    ret = poll_durable_motion(service, now_ms);
    if (ret != HOST_SERVICE_OK) remember_error(service, ret);

    while (processed_events < HOST_SERVICE_RX_EVENT_BUDGET) {
        bool response_available = false;
        struct host_transport *rx_transport = &service->transport;

        /* 先检查队首，响应空间不足时保留原事件，避免消费后丢最终响应。
         * transport1 优先；为空时再取第二条链路 transport2。 */
        ret = host_transport_peek_rx_event(rx_transport, 0U, &event);
        if (ret == HOST_TRANSPORT_ERR_RX_EMPTY &&
            service->transport2.initialized) {
            rx_transport = &service->transport2;
            ret = host_transport_peek_rx_event(rx_transport, 0U, &event);
        }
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

        ret = host_transport_pop_rx_event(rx_transport, &event);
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
    ret = perform_fault_safety_stop(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }
    ret = poll_fault_events(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }
    ret = flush_pending_responses(service);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    if (service->aux_service.io != NULL) {
        ret = aux_io_update(service->aux_service.io, now_ms);
        if (ret != AUX_IO_OK) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        }
    }

    /* Retry/timeout handling is polled after response and safety work.
     * Transport pop order still gives response/safety precedence over this
     * bounded diagnostic slot, so a diagnostic fragment cannot block safety. */
    ret = poll_diagnostic_stream(service, now_ms);
    if (ret != HOST_SERVICE_OK) {
        remember_error(service, ret);
        if (first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    ret = poll_prefault_status(service, now_ms);
    if (ret != HOST_SERVICE_OK && first_error == HOST_SERVICE_OK) {
        first_error = ret;
    }

    if (time_reached(now_ms, service->next_status_ms)) {
        if (host_service_safety_job_pending(service)) {
            /* 安全操作优先：本轮跳过状态上报，等安全 Job 完成后再补发。 */
        } else {
            ret = host_service_publish_status(service, now_ms);
            if (ret != HOST_SERVICE_OK && first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        }
    }

    /* Normal 500 ms status publication can also discover a new fault. */
    ret = perform_fault_safety_stop(service, now_ms);
    if (ret != HOST_SERVICE_OK && first_error == HOST_SERVICE_OK) {
        first_error = ret;
    }
    ret = poll_fault_events(service, now_ms);
    if (ret != HOST_SERVICE_OK && first_error == HOST_SERVICE_OK) {
        first_error = ret;
    }

    sample_prefault_history(service, now_ms);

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

/* 取出第二条主机链路（USART2）的一帧完整发送数据。 */
int host_service_pop_tx_bytes2(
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
    return host_transport_pop_tx_bytes(&service->transport2, buffer, capacity,
                                       length);
}

int host_service_last_error(const struct host_service *service)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return service->last_error;
}
