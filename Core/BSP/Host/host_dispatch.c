/**
 * @file    host_dispatch.c
 * @brief   上位机电机控制命令的准备、执行编排与响应完成。
 *
 * Prepare 只解析协议并生成值语义 Job/Completion；实际 motor_* 调用全部
 * 集中在 host_motor_job_execute()。Complete 只消费执行结果，不再次访问
 * 电机、Modbus、UART 或看门狗对象。
 */
#include "host_dispatch.h"

#include <string.h>

#include "host_status_reporter.h"

static bool axis_is_single(uint8_t axis)
{
    return axis >= 1U && axis <= HOST_DISPATCH_AXIS_COUNT;
}

static struct motor_base *dispatch_axis(
    const struct host_dispatch *dispatch,
    uint8_t axis)
{
    if (dispatch == NULL || !axis_is_single(axis)) {
        return NULL;
    }
    return dispatch->axes[axis - 1U];
}

static enum host_motor_job_operation operation_for_command(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_GET_DEVICE_INFO:
        return HOST_MOTOR_JOB_DEVICE_INFO;
    case HOST_PROTOCOL_CMD_HEARTBEAT:
        return HOST_MOTOR_JOB_HEARTBEAT;
    case HOST_PROTOCOL_CMD_CLEAR_WATCHDOG:
        return HOST_MOTOR_JOB_CLEAR_WATCHDOG;
    case HOST_PROTOCOL_CMD_ENABLE:
        return HOST_MOTOR_JOB_ENABLE;
    case HOST_PROTOCOL_CMD_DISABLE:
        return HOST_MOTOR_JOB_DISABLE;
    case HOST_PROTOCOL_CMD_STOP:
        return HOST_MOTOR_JOB_STOP;
    case HOST_PROTOCOL_CMD_STOP_ALL:
        return HOST_MOTOR_JOB_STOP_ALL;
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
        return HOST_MOTOR_JOB_MOVE_RELATIVE;
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
        return HOST_MOTOR_JOB_MOVE_ABSOLUTE;
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
        return HOST_MOTOR_JOB_SET_VELOCITY;
    case HOST_PROTOCOL_CMD_GET_STATUS:
        return HOST_MOTOR_JOB_GET_STATUS;
    case HOST_PROTOCOL_CMD_GET_MODE:
        return HOST_MOTOR_JOB_GET_MODE;
    case HOST_PROTOCOL_CMD_SET_MODE:
        return HOST_MOTOR_JOB_SET_MODE;
    default:
        return HOST_MOTOR_JOB_NONE;
    }
}

static bool command_requires_heartbeat(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_ENABLE:
    case HOST_PROTOCOL_CMD_SET_MODE:
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
        return true;
    default:
        return false;
    }
}

static uint16_t map_motor_result(int result)
{
    switch (result) {
    case MOTOR_OK:
        return HOST_PROTOCOL_RESULT_OK;
    case MOTOR_ERR_INVALID:
        return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    case MOTOR_ERR_NOT_INITIALIZED:
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    case MOTOR_ERR_NOT_IMPLEMENTED:
        return HOST_PROTOCOL_RESULT_NOT_SUPPORTED;
    case MOTOR_ERR_TIMEOUT:
        return HOST_PROTOCOL_RESULT_TIMEOUT;
    case MOTOR_ERR_IO:
        return HOST_PROTOCOL_RESULT_COMMUNICATION;
    case MOTOR_ERR_PROTOCOL:
        return HOST_PROTOCOL_RESULT_PROTOCOL;
    case MOTOR_ERR_DEVICE:
        return HOST_PROTOCOL_RESULT_DEVICE_REJECTED;
    case MOTOR_ERR_BUSY:
        return HOST_PROTOCOL_RESULT_BUSY;
    case MOTOR_ERR_RANGE:
        return HOST_PROTOCOL_RESULT_RANGE;
    case MOTOR_ERR_FAULT:
        return HOST_PROTOCOL_RESULT_FAULT;
    default:
        /* 未知内部错误按通信失败处理，不把负值直接转成协议码。 */
        return HOST_PROTOCOL_RESULT_COMMUNICATION;
    }
}

static uint16_t map_watchdog_result(int result)
{
    switch (result) {
    case HOST_WATCHDOG_OK:
        return HOST_PROTOCOL_RESULT_OK;
    case HOST_WATCHDOG_ERR_NOT_READY:
    case HOST_WATCHDOG_ERR_NO_RECENT_HEARTBEAT:
        return HOST_PROTOCOL_RESULT_WATCHDOG_NOT_READY;
    case HOST_WATCHDOG_ERR_NOT_INITIALIZED:
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    default:
        return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    }
}

static uint16_t watchdog_gate(const struct host_dispatch *dispatch,
                              uint8_t command)
{
    if (!command_requires_heartbeat(command)) {
        return HOST_PROTOCOL_RESULT_OK;
    }
    if (dispatch == NULL || dispatch->watchdog == NULL) {
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    }
    if (host_watchdog_is_latched(dispatch->watchdog)) {
        return HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED;
    }
    if (!host_watchdog_is_ready(dispatch->watchdog)) {
        return HOST_PROTOCOL_RESULT_WATCHDOG_NOT_READY;
    }
    return HOST_PROTOCOL_RESULT_OK;
}

static void completion_begin(
    struct host_motor_completion *completion,
    const struct host_protocol_frame *request,
    enum host_motor_job_operation operation)
{
    if (completion == NULL || request == NULL) {
        return;
    }

    completion->valid = true;
    completion->operation = operation;
    completion->sequence = request->sequence;
    completion->command = request->command;
    completion->axis = request->axis;
}

static void completion_set_protocol_result(
    struct host_motor_completion *completion,
    uint16_t result)
{
    if (completion == NULL) {
        return;
    }
    completion->protocol_result_valid = true;
    completion->protocol_result = result;
    completion->motor_result = result == HOST_PROTOCOL_RESULT_OK
                                   ? MOTOR_OK
                                   : MOTOR_ERR_INVALID;
}

static void capture_watchdog_snapshot(
    const struct host_dispatch *dispatch,
    struct host_motor_completion *completion)
{
    if (completion == NULL) {
        return;
    }

    completion->watchdog_state_valid = false;
    completion->watchdog_latched = false;
    if (dispatch == NULL || dispatch->watchdog == NULL) {
        return;
    }
    if (host_watchdog_get_state(dispatch->watchdog) ==
        HOST_WATCHDOG_STATE_INVALID) {
        return;
    }

    completion->watchdog_state_valid = true;
    completion->watchdog_latched =
        host_watchdog_is_latched(dispatch->watchdog);
}

static int response_set_result(struct host_protocol_frame *response,
                               uint16_t result)
{
    if (response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    response->payload_length = 2U;
    return host_protocol_payload_write_u16(response->payload,
                                           response->payload_length,
                                           0U, result);
}

static int response_set_result_u8(struct host_protocol_frame *response,
                                  uint16_t result,
                                  uint8_t value)
{
    int ret;

    if (response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (result != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response, result);
    }

    response->payload_length = 3U;
    ret = host_protocol_payload_write_u16(response->payload,
                                          response->payload_length,
                                          0U, result);
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload,
                                              response->payload_length,
                                              2U, value);
    }
    return ret;
}

static int finish_response(struct host_protocol_frame *response,
                           bool *has_response)
{
    int ret;

    if (response == NULL || has_response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    ret = host_protocol_validate_frame(response);
    if (ret == HOST_PROTOCOL_OK) {
        *has_response = true;
    }
    return ret;
}

static uint16_t completion_result(
    const struct host_motor_completion *completion)
{
    if (completion == NULL) {
        return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    }
    if (completion->protocol_result_valid) {
        return completion->protocol_result;
    }
    return map_motor_result(completion->motor_result);
}

static int build_device_info_response(
    const struct host_motor_completion *completion,
    struct host_protocol_frame *response)
{
    uint8_t index;
    int ret;

    if (completion == NULL || response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    if (completion_result(completion) != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response, completion_result(completion));
    }
    if (completion->device_info_count == 0U ||
        completion->device_info_count > HOST_DISPATCH_AXIS_COUNT) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_PROTOCOL);
    }

    response->payload_length =
        (uint16_t)(3U + (uint16_t)completion->device_info_count * 4U);
    ret = host_protocol_payload_write_u16(response->payload,
                                          response->payload_length,
                                          0U, HOST_PROTOCOL_RESULT_OK);
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload,
                                             response->payload_length,
                                             2U,
                                             completion->device_info_count);
    }

    for (index = 0U; ret == HOST_PROTOCOL_OK &&
                    index < completion->device_info_count; ++index) {
        const struct host_motor_device_info *info =
            &completion->device_info[index];
        uint16_t offset = (uint16_t)(3U + (uint16_t)index * 4U);

        ret = host_protocol_payload_write_u8(response->payload,
                                             response->payload_length,
                                             offset, info->axis);
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u8(response->payload,
                                                 response->payload_length,
                                                 (uint16_t)(offset + 1U),
                                                 info->device_type);
        }
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u8(response->payload,
                                                 response->payload_length,
                                                 (uint16_t)(offset + 2U),
                                                 info->position_unit);
        }
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u8(response->payload,
                                                 response->payload_length,
                                                 (uint16_t)(offset + 3U),
                                                 info->velocity_unit);
        }
    }
    return ret;
}

static uint16_t host_data_valid_from_motor(uint32_t valid_fields)
{
    uint16_t data_valid = 0U;

    if ((valid_fields & MOTOR_STATUS_VALID_POSITION) != 0U) {
        data_valid = (uint16_t)(data_valid |
                                HOST_STATUS_REPORTER_DATA_VALID_POSITION);
    }
    if ((valid_fields & MOTOR_STATUS_VALID_VELOCITY) != 0U) {
        data_valid = (uint16_t)(data_valid |
                                HOST_STATUS_REPORTER_DATA_VALID_VELOCITY);
    }
    if ((valid_fields & MOTOR_STATUS_VALID_CURRENT) != 0U) {
        data_valid = (uint16_t)(data_valid |
                                HOST_STATUS_REPORTER_DATA_VALID_CURRENT);
    }
    if ((valid_fields & MOTOR_STATUS_VALID_TEMPERATURE) != 0U) {
        data_valid = (uint16_t)(data_valid |
                                HOST_STATUS_REPORTER_DATA_VALID_TEMPERATURE);
    }
    if ((valid_fields & MOTOR_STATUS_VALID_ALARM) != 0U) {
        data_valid = (uint16_t)(data_valid |
                                HOST_STATUS_REPORTER_DATA_VALID_ALARM);
    }
    return data_valid;
}

static void host_status_from_motor(
    const struct motor_status *status,
    struct host_status_reporter_snapshot *snapshot)
{
    uint32_t state_flags;

    if (status == NULL || snapshot == NULL) {
        return;
    }

    snapshot->data_valid = host_data_valid_from_motor(status->valid_fields);
    snapshot->alarm_code = status->alarm_code;
    snapshot->position = status->position;
    snapshot->velocity = status->velocity;
    snapshot->current_raw = status->current;
    snapshot->temperature_raw = status->temperature;

    state_flags = status->state_flags;
    snapshot->state_valid = (uint16_t)(
        HOST_STATUS_REPORTER_STATE_ENABLED |
        HOST_STATUS_REPORTER_STATE_RUNNING |
        HOST_STATUS_REPORTER_STATE_BUSY |
        HOST_STATUS_REPORTER_STATE_FAULT);
    if ((state_flags & MOTOR_STATE_ENABLED) != 0U) {
        snapshot->state_flags = (uint16_t)(snapshot->state_flags |
                                           HOST_STATUS_REPORTER_STATE_ENABLED);
    }
    if ((state_flags & MOTOR_STATE_RUNNING) != 0U) {
        snapshot->state_flags = (uint16_t)(snapshot->state_flags |
                                           HOST_STATUS_REPORTER_STATE_RUNNING);
    }
    if ((state_flags & MOTOR_STATE_BUSY) != 0U) {
        snapshot->state_flags = (uint16_t)(snapshot->state_flags |
                                           HOST_STATUS_REPORTER_STATE_BUSY);
    }
    if ((state_flags & MOTOR_STATE_FAULT) != 0U) {
        snapshot->state_flags = (uint16_t)(snapshot->state_flags |
                                           HOST_STATUS_REPORTER_STATE_FAULT);
    }
    /* 只有驱动明确报告时，才把 TARGET_REACHED 作为有效状态。 */
    if ((state_flags & MOTOR_STATE_TARGET_REACHED) != 0U) {
        snapshot->state_flags = (uint16_t)(snapshot->state_flags |
                                           HOST_STATUS_REPORTER_STATE_TARGET_REACHED);
        snapshot->state_valid = (uint16_t)(snapshot->state_valid |
                                           HOST_STATUS_REPORTER_STATE_TARGET_REACHED);
    }
}

static int build_status_response(
    const struct host_motor_completion *completion,
    struct host_protocol_frame *response)
{
    struct host_status_reporter_snapshot snapshot;

    if (completion == NULL || response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.result = completion_result(completion);
    if (completion->status_valid) {
        host_status_from_motor(&completion->status, &snapshot);
    }
    if (completion->encoder_position_valid) {
        snapshot.data_valid = (uint16_t)(
            snapshot.data_valid |
            HOST_STATUS_REPORTER_DATA_VALID_ENCODER_POSITION);
        snapshot.encoder_position = completion->encoder_position;
    }
    snapshot.watchdog_state_valid = completion->watchdog_state_valid;
    snapshot.watchdog_latched = completion->watchdog_latched;

    response->payload_length = HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE;
    return host_status_reporter_build_payload(&snapshot, response->payload,
                                              sizeof(response->payload));
}

static int build_stop_all_response(
    const struct host_motor_completion *completion,
    struct host_protocol_frame *response)
{
    uint16_t axis_results[HOST_DISPATCH_AXIS_COUNT];
    uint16_t overall = HOST_PROTOCOL_RESULT_OK;
    uint8_t axis;
    int ret;

    if (completion == NULL || response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        axis_results[axis] = map_motor_result(completion->stop_results[axis]);
        if (axis_results[axis] != HOST_PROTOCOL_RESULT_OK) {
            overall = HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK;
        }
    }
    if (completion->protocol_result_valid &&
        completion->protocol_result != HOST_PROTOCOL_RESULT_OK) {
        overall = completion->protocol_result;
    }

    response->payload_length = 8U;
    ret = host_protocol_payload_write_u16(response->payload,
                                          response->payload_length,
                                          0U, overall);
    for (axis = 0U; ret == HOST_PROTOCOL_OK &&
                    axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        ret = host_protocol_payload_write_u16(
            response->payload, response->payload_length,
            (uint16_t)((axis + 1U) * 2U), axis_results[axis]);
    }
    return ret;
}

void host_dispatch_init(
    struct host_dispatch *dispatch,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_watchdog *watchdog)
{
    if (dispatch == NULL) {
        return;
    }

    memset(dispatch, 0, sizeof(*dispatch));
    dispatch->watchdog = watchdog;
    if (axes != NULL) {
        memcpy(dispatch->axes, axes, sizeof(dispatch->axes));
    }

    dispatch->device_info[0].device_type = HOST_DISPATCH_DEVICE_PMC006B6;
    dispatch->device_info[0].position_unit =
        HOST_DISPATCH_POSITION_UNIT_PMC_NATIVE;
    dispatch->device_info[0].velocity_unit = HOST_DISPATCH_VELOCITY_UNIT_PPS;
    dispatch->device_info[1] = dispatch->device_info[0];
    dispatch->device_info[2].device_type = HOST_DISPATCH_DEVICE_YZ_AIM;
    dispatch->device_info[2].position_unit =
        HOST_DISPATCH_POSITION_UNIT_YZ_AIM_NATIVE;
    dispatch->device_info[2].velocity_unit = HOST_DISPATCH_VELOCITY_UNIT_RPM;
}

int host_dispatch_prepare(
    struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    uint32_t now_ms,
    struct host_motor_job *job,
    struct host_motor_completion *completion,
    bool *needs_execution)
{
    enum host_motor_job_operation operation;
    struct motor_base *motor;
    uint16_t result;
    int ret;

    if (dispatch == NULL || request == NULL || job == NULL ||
        completion == NULL || needs_execution == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    host_motor_job_init(job);
    host_motor_completion_init(completion);
    *needs_execution = false;

    ret = host_protocol_validate_frame(request);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (request->type != HOST_PROTOCOL_TYPE_REQUEST) {
        return HOST_PROTOCOL_ERR_INVALID_TYPE;
    }

    /* poll 只推进租约状态；锁存后的安全停机仍由任务层负责。 */
    if (dispatch->watchdog != NULL) {
        (void)host_watchdog_poll(dispatch->watchdog, now_ms);
    }

    operation = operation_for_command(request->command);
    completion_begin(completion, request, operation);
    job->operation = operation;
    job->sequence = request->sequence;
    job->command = request->command;
    job->axis = request->axis;

    if (operation == HOST_MOTOR_JOB_NONE) {
        completion_set_protocol_result(completion,
                                       HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND);
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    if (operation == HOST_MOTOR_JOB_HEARTBEAT) {
        completion->response_required = false;
        completion->motor_result = dispatch->watchdog == NULL
                                       ? MOTOR_ERR_NOT_INITIALIZED
                                       : host_watchdog_on_valid_heartbeat(
                                             dispatch->watchdog, now_ms) ==
                                             HOST_WATCHDOG_OK
                                             ? MOTOR_OK
                                             : MOTOR_ERR_INVALID;
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    if (operation == HOST_MOTOR_JOB_CLEAR_WATCHDOG) {
        if (dispatch->watchdog == NULL) {
            completion_set_protocol_result(
                completion, HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
        } else {
            completion_set_protocol_result(
                completion,
                map_watchdog_result(host_watchdog_clear(
                    dispatch->watchdog, now_ms)));
        }
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    if (operation == HOST_MOTOR_JOB_DEVICE_INFO) {
        uint8_t count = request->axis == HOST_DISPATCH_BROADCAST_AXIS
                            ? (uint8_t)HOST_DISPATCH_AXIS_COUNT
                            : 1U;
        uint8_t first_axis = request->axis == HOST_DISPATCH_BROADCAST_AXIS
                                 ? 1U
                                 : request->axis;
        uint8_t index;

        completion_set_protocol_result(completion, HOST_PROTOCOL_RESULT_OK);
        completion->device_info_count = count;
        for (index = 0U; index < count; ++index) {
            uint8_t axis = (uint8_t)(first_axis + index);
            completion->device_info[index].axis = axis;
            completion->device_info[index].device_type =
                dispatch->device_info[axis - 1U].device_type;
            completion->device_info[index].position_unit =
                dispatch->device_info[axis - 1U].position_unit;
            completion->device_info[index].velocity_unit =
                dispatch->device_info[axis - 1U].velocity_unit;
        }
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    /* STOP_ALL uses broadcast axis 0. Keep it out of the single-axis lookup
     * path; per-axis capability checks and stop calls belong to the executor. */
    if (operation == HOST_MOTOR_JOB_STOP_ALL) {
        if (request->axis != HOST_DISPATCH_BROADCAST_AXIS) {
            completion_set_protocol_result(
                completion, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
            capture_watchdog_snapshot(dispatch, completion);
            return HOST_PROTOCOL_OK;
        }
        job->valid = true;
        *needs_execution = true;
        return HOST_PROTOCOL_OK;
    }

    if (operation == HOST_MOTOR_JOB_SET_MODE) {
        if (host_protocol_payload_read_u8(request->payload,
                                          request->payload_length,
                                          0U,
                                          &job->argument.mode) !=
            HOST_PROTOCOL_OK) {
            completion_set_protocol_result(
                completion, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
            return HOST_PROTOCOL_OK;
        }
        if (!host_motor_job_mode_is_valid(job->argument.mode)) {
            completion_set_protocol_result(completion, HOST_PROTOCOL_RESULT_RANGE);
            return HOST_PROTOCOL_OK;
        }
    } else if (operation == HOST_MOTOR_JOB_MOVE_RELATIVE ||
               operation == HOST_MOTOR_JOB_MOVE_ABSOLUTE) {
        if (host_protocol_payload_read_i64(request->payload,
                                           request->payload_length,
                                           0U,
                                           &job->argument.position) !=
            HOST_PROTOCOL_OK) {
            completion_set_protocol_result(
                completion, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
            return HOST_PROTOCOL_OK;
        }
        if (operation == HOST_MOTOR_JOB_MOVE_ABSOLUTE &&
            job->argument.position == 0) {
            /* 绝对位置 0 在设备协议中是明确的非法输入；不排队。 */
            completion_set_protocol_result(completion, HOST_PROTOCOL_RESULT_RANGE);
            return HOST_PROTOCOL_OK;
        }
    } else if (operation == HOST_MOTOR_JOB_SET_VELOCITY) {
        if (host_protocol_payload_read_i32(request->payload,
                                           request->payload_length,
                                           0U,
                                           &job->argument.velocity) !=
            HOST_PROTOCOL_OK) {
            completion_set_protocol_result(
                completion, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
            return HOST_PROTOCOL_OK;
        }
    }

    /* 轴 3 的 ERA 专用功能不伪装成 PMC006B6 工作模式。 */
    if ((operation == HOST_MOTOR_JOB_GET_MODE ||
         operation == HOST_MOTOR_JOB_SET_MODE) && request->axis == 3U) {
        completion_set_protocol_result(completion,
                                       HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    motor = dispatch_axis(dispatch, request->axis);
    if (motor == NULL) {
        completion_set_protocol_result(completion,
                                       HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    result = host_motor_job_capability_result(motor, operation);
    if (result != HOST_PROTOCOL_RESULT_OK) {
        completion_set_protocol_result(completion, result);
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    result = watchdog_gate(dispatch, request->command);
    if (result != HOST_PROTOCOL_RESULT_OK) {
        completion_set_protocol_result(completion, result);
        capture_watchdog_snapshot(dispatch, completion);
        return HOST_PROTOCOL_OK;
    }

    job->valid = true;
    *needs_execution = true;
    return HOST_PROTOCOL_OK;
}

int host_dispatch_complete(
    const struct host_motor_completion *completion,
    struct host_protocol_frame *response,
    bool *has_response)
{
    uint16_t result;
    int ret;

    if (completion == NULL || response == NULL || has_response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    *has_response = false;
    if (!completion->valid) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (!completion->response_required) {
        return HOST_PROTOCOL_OK;
    }

    host_protocol_frame_init(response, HOST_PROTOCOL_TYPE_RESPONSE,
                             completion->sequence, completion->command,
                             completion->axis);
    result = completion_result(completion);

    switch (completion->operation) {
    case HOST_MOTOR_JOB_DEVICE_INFO:
        ret = build_device_info_response(completion, response);
        break;
    case HOST_MOTOR_JOB_GET_STATUS:
        ret = build_status_response(completion, response);
        break;
    case HOST_MOTOR_JOB_GET_MODE:
    case HOST_MOTOR_JOB_SET_MODE:
        ret = completion->mode_valid && result == HOST_PROTOCOL_RESULT_OK
                  ? response_set_result_u8(response, result,
                                           (uint8_t)completion->mode)
                  : response_set_result(response, result);
        break;
    case HOST_MOTOR_JOB_STOP_ALL:
        ret = build_stop_all_response(completion, response);
        break;
    default:
        ret = response_set_result(response, result);
        break;
    }
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    return finish_response(response, has_response);
}

int host_dispatch_handle(
    struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    uint32_t now_ms,
    struct host_protocol_frame *response,
    bool *has_response)
{
    struct host_motor_job job;
    struct host_motor_completion completion;
    bool needs_execution;
    int execute_result;
    int ret;

    if (dispatch == NULL || request == NULL || response == NULL ||
        has_response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    ret = host_dispatch_prepare(dispatch, request, now_ms, &job, &completion,
                                &needs_execution);
    if (ret != HOST_PROTOCOL_OK) {
        *has_response = false;
        return ret;
    }

    if (needs_execution) {
        execute_result = host_motor_job_execute(&job, dispatch->axes,
                                                &completion);
        (void)execute_result;
        /* execute 会重新初始化 Completion；快照必须在执行后重新采集。 */
        capture_watchdog_snapshot(dispatch, &completion);
    }
    return host_dispatch_complete(&completion, response, has_response);
}
