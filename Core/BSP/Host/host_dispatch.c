/**
 * @file    host_dispatch.c
 * @brief   上位机电机控制命令业务分发。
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
        /* 未知的内部错误按通信失败处理，不把负值直接转成协议码。 */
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

static bool mode_is_valid(uint8_t mode)
{
    return mode == HOST_PROTOCOL_MODE_POSITION ||
           mode == HOST_PROTOCOL_MODE_VELOCITY ||
           mode == HOST_PROTOCOL_MODE_PP ||
           mode == HOST_PROTOCOL_MODE_PV;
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

static motor_capability_mask_t control_capability_for_command(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_ENABLE:
        return MOTOR_CAP_ENABLE;
    case HOST_PROTOCOL_CMD_DISABLE:
        return MOTOR_CAP_DISABLE;
    case HOST_PROTOCOL_CMD_STOP:
        return MOTOR_CAP_STOP;
    default:
        return 0U;
    }
}

static motor_capability_mask_t motion_capability_for_command(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
        return MOTOR_CAP_MOVE_RELATIVE;
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
        return MOTOR_CAP_MOVE_ABSOLUTE;
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
        return MOTOR_CAP_SET_VELOCITY;
    default:
        return 0U;
    }
}

static uint16_t capability_result(const struct motor_base *motor,
                                  motor_capability_mask_t capability)
{
    if (motor == NULL) {
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    }
    if (capability == 0U || !motor_has_capability(motor, capability)) {
        return HOST_PROTOCOL_RESULT_NOT_SUPPORTED;
    }
    return HOST_PROTOCOL_RESULT_OK;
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

static int build_device_info_response(
    const struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    struct host_protocol_frame *response)
{
    uint8_t count;
    uint8_t first_axis;
    uint8_t index;
    int ret;

    count = request->axis == HOST_DISPATCH_BROADCAST_AXIS
                ? (uint8_t)HOST_DISPATCH_AXIS_COUNT
                : 1U;
    first_axis = request->axis == HOST_DISPATCH_BROADCAST_AXIS
                     ? 1U
                     : request->axis;
    response->payload_length = (uint16_t)(3U + (uint16_t)count * 4U);

    ret = host_protocol_payload_write_u16(response->payload,
                                          response->payload_length,
                                          0U,
                                          HOST_PROTOCOL_RESULT_OK);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    ret = host_protocol_payload_write_u8(response->payload,
                                         response->payload_length,
                                         2U, count);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }

    for (index = 0U; index < count; ++index) {
        uint8_t axis = (uint8_t)(first_axis + index);
        const struct host_dispatch_device_info *info =
            &dispatch->device_info[axis - 1U];
        uint16_t offset = (uint16_t)(3U + (uint16_t)index * 4U);

        ret = host_protocol_payload_write_u8(response->payload,
                                             response->payload_length,
                                             offset, axis);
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
        if (ret != HOST_PROTOCOL_OK) {
            return ret;
        }
    }
    return HOST_PROTOCOL_OK;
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

static void host_status_from_motor(const struct motor_status *status,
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
    /* get_status 成功表示这些通用状态位来自同一次设备读取。 */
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
    /* 只转发驱动已经明确置位的 TARGET_REACHED，不把非 busy 当作到位。 */
    if ((state_flags & MOTOR_STATE_TARGET_REACHED) != 0U) {
        snapshot->state_flags = (uint16_t)(snapshot->state_flags |
                                           HOST_STATUS_REPORTER_STATE_TARGET_REACHED);
        snapshot->state_valid = (uint16_t)(snapshot->state_valid |
                                           HOST_STATUS_REPORTER_STATE_TARGET_REACHED);
    }
}

static void host_status_add_watchdog(
    const struct host_dispatch *dispatch,
    struct host_status_reporter_snapshot *snapshot)
{
    if (dispatch == NULL || snapshot == NULL || dispatch->watchdog == NULL) {
        return;
    }
    if (host_watchdog_get_state(dispatch->watchdog) ==
        HOST_WATCHDOG_STATE_INVALID) {
        return;
    }
    snapshot->watchdog_state_valid = true;
    snapshot->watchdog_latched =
        host_watchdog_is_latched(dispatch->watchdog);
}

static int build_status_response(const struct host_dispatch *dispatch,
                                 uint8_t axis,
                                 struct host_protocol_frame *response)
{
    struct host_status_reporter_snapshot snapshot;
    struct motor_status status;
    struct motor_base *motor;
    int result;
    int ret;

    memset(&snapshot, 0, sizeof(snapshot));
    memset(&status, 0, sizeof(status));
    motor = dispatch_axis(dispatch, axis);
    if (motor == NULL) {
        result = MOTOR_ERR_NOT_INITIALIZED;
    } else if (!motor_has_capability(motor, MOTOR_CAP_GET_STATUS)) {
        result = MOTOR_ERR_NOT_IMPLEMENTED;
    } else {
        result = motor_get_status(motor, &status);
    }

    snapshot.result = map_motor_result(result);
    if (result == MOTOR_OK) {
        host_status_from_motor(&status, &snapshot);
        if (motor_has_capability(motor, MOTOR_CAP_GET_ENCODER_POSITION)) {
            int encoder_result = motor_get_encoder_position(
                motor, &snapshot.encoder_position);
            if (encoder_result == MOTOR_OK) {
                snapshot.data_valid = (uint16_t)(
                    snapshot.data_valid |
                    HOST_STATUS_REPORTER_DATA_VALID_ENCODER_POSITION);
            } else {
                snapshot.encoder_position = 0;
            }
        }
    }
    host_status_add_watchdog(dispatch, &snapshot);

    response->payload_length = HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE;
    ret = host_status_reporter_build_payload(&snapshot, response->payload,
                                             sizeof(response->payload));
    return ret;
}

static int handle_single_motor_result(
    const struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    struct host_protocol_frame *response,
    int motor_result)
{
    uint16_t result_code;
    struct motor_base *motor;

    motor = dispatch_axis(dispatch, request->axis);
    if (motor == NULL) {
        result_code = HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    } else {
        result_code = map_motor_result(motor_result);
    }
    return response_set_result(response, result_code);
}

static int handle_control_command(struct host_dispatch *dispatch,
                                  const struct host_protocol_frame *request,
                                  struct host_protocol_frame *response)
{
    struct motor_base *motor;
    motor_capability_mask_t capability;
    uint16_t gate_result;
    int result;

    motor = dispatch_axis(dispatch, request->axis);
    if (motor == NULL) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
    }

    capability = control_capability_for_command(request->command);
    if (capability_result(motor, capability) != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    }

    gate_result = watchdog_gate(dispatch, request->command);
    if (gate_result != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response, gate_result);
    }

    switch (request->command) {
    case HOST_PROTOCOL_CMD_ENABLE:
        result = motor_enable(motor);
        break;
    case HOST_PROTOCOL_CMD_DISABLE:
        result = motor_disable(motor);
        break;
    case HOST_PROTOCOL_CMD_STOP:
        result = motor_stop(motor);
        break;
    default:
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND);
    }
    return handle_single_motor_result(dispatch, request, response, result);
}

static int handle_motion_command(struct host_dispatch *dispatch,
                                 const struct host_protocol_frame *request,
                                 struct host_protocol_frame *response)
{
    struct motor_base *motor;
    motor_capability_mask_t capability;
    uint16_t gate_result;
    int result;

    motor = dispatch_axis(dispatch, request->axis);
    if (motor == NULL) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
    }

    capability = motion_capability_for_command(request->command);
    if (capability_result(motor, capability) != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    }

    gate_result = watchdog_gate(dispatch, request->command);
    if (gate_result != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response, gate_result);
    }

    switch (request->command) {
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE: {
        int64_t position = 0;
        if (host_protocol_payload_read_i64(request->payload,
                                            request->payload_length,
                                            0U, &position) !=
            HOST_PROTOCOL_OK) {
            return response_set_result(response,
                                       HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
        }
        result = motor_move_relative(motor, position);
        break;
    }
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE: {
        int64_t position = 0;
        if (host_protocol_payload_read_i64(request->payload,
                                            request->payload_length,
                                            0U, &position) !=
            HOST_PROTOCOL_OK) {
            return response_set_result(response,
                                       HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
        }
        result = motor_move_absolute(motor, position);
        break;
    }
    case HOST_PROTOCOL_CMD_SET_VELOCITY: {
        int32_t velocity = 0;
        if (host_protocol_payload_read_i32(request->payload,
                                            request->payload_length,
                                            0U, &velocity) !=
            HOST_PROTOCOL_OK) {
            return response_set_result(response,
                                       HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
        }
        result = motor_set_velocity(motor, velocity);
        break;
    }
    default:
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND);
    }
    return handle_single_motor_result(dispatch, request, response, result);
}

static int handle_stop_all(const struct host_dispatch *dispatch,
                           struct host_protocol_frame *response)
{
    uint16_t axis_results[HOST_DISPATCH_AXIS_COUNT];
    uint16_t overall = HOST_PROTOCOL_RESULT_OK;
    uint8_t axis;
    int ret;

    for (axis = 1U; axis <= HOST_DISPATCH_AXIS_COUNT; ++axis) {
        struct motor_base *motor = dispatch_axis(dispatch, axis);
        int motor_result;

        if (motor == NULL) {
            motor_result = MOTOR_ERR_NOT_INITIALIZED;
        } else if (!motor_has_capability(motor, MOTOR_CAP_STOP)) {
            /* STOP_ALL 仍逐轴尝试；单轴不支持不能阻断其他轴。 */
            motor_result = MOTOR_ERR_NOT_IMPLEMENTED;
        } else {
            motor_result = motor_stop(motor);
        }
        axis_results[axis - 1U] = map_motor_result(motor_result);
        if (axis_results[axis - 1U] != HOST_PROTOCOL_RESULT_OK) {
            overall = HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK;
        }
    }

    response->payload_length = 8U;
    ret = host_protocol_payload_write_u16(response->payload,
                                          response->payload_length,
                                          0U, overall);
    for (axis = 1U; ret == HOST_PROTOCOL_OK &&
                    axis <= HOST_DISPATCH_AXIS_COUNT; ++axis) {
        ret = host_protocol_payload_write_u16(
            response->payload, response->payload_length,
            (uint16_t)(axis * 2U), axis_results[axis - 1U]);
    }
    return ret;
}

static int handle_get_mode(const struct host_dispatch *dispatch,
                           const struct host_protocol_frame *request,
                           struct host_protocol_frame *response)
{
    struct motor_base *motor;
    uint32_t mode = 0U;
    int result;

    /* YZ-AIM 的 special-function 不是 PMC006B6 工作模式。 */
    if (request->axis == 3U) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    }
    motor = dispatch_axis(dispatch, request->axis);
    if (motor == NULL) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
    }
    if (capability_result(motor, MOTOR_CAP_GET_MODE) !=
        HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    }
    result = motor_get_mode(motor, &mode);
    if (result != MOTOR_OK) {
        return response_set_result(response, map_motor_result(result));
    }
    if (mode > UINT8_MAX || !mode_is_valid((uint8_t)mode)) {
        return response_set_result(response, HOST_PROTOCOL_RESULT_PROTOCOL);
    }
    return response_set_result_u8(response, HOST_PROTOCOL_RESULT_OK,
                                  (uint8_t)mode);
}

static int handle_set_mode(struct host_dispatch *dispatch,
                           const struct host_protocol_frame *request,
                           struct host_protocol_frame *response)
{
    struct motor_base *motor;
    uint8_t mode = 0U;
    uint32_t effective_mode = 0U;
    uint16_t gate_result;
    int result;

    /* 轴 3 的 ERA special-function 不冒充 PMC006B6 工作模式。 */
    if (request->axis == 3U) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    }
    if (host_protocol_payload_read_u8(request->payload,
                                      request->payload_length,
                                      0U, &mode) != HOST_PROTOCOL_OK) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    }
    if (!mode_is_valid(mode)) {
        return response_set_result(response, HOST_PROTOCOL_RESULT_RANGE);
    }
    motor = dispatch_axis(dispatch, request->axis);
    if (motor == NULL) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
    }
    /* SET_MODE 的契约包含写入后读回；缺少任一能力时不得先写设备。 */
    if (capability_result(motor, MOTOR_CAP_SET_MODE) !=
            HOST_PROTOCOL_RESULT_OK ||
        capability_result(motor, MOTOR_CAP_GET_MODE) !=
            HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response,
                                   HOST_PROTOCOL_RESULT_NOT_SUPPORTED);
    }
    gate_result = watchdog_gate(dispatch, request->command);
    if (gate_result != HOST_PROTOCOL_RESULT_OK) {
        return response_set_result(response, gate_result);
    }

    /* 具体驱动在对象锁内执行 busy 策略、写入和设备侧读回。 */
    result = motor_set_mode(motor, mode);
    if (result != MOTOR_OK) {
        return response_set_result(response, map_motor_result(result));
    }
    result = motor_get_mode(motor, &effective_mode);
    if (result != MOTOR_OK) {
        return response_set_result(response, map_motor_result(result));
    }
    if (effective_mode > UINT8_MAX ||
        !mode_is_valid((uint8_t)effective_mode)) {
        return response_set_result(response, HOST_PROTOCOL_RESULT_PROTOCOL);
    }
    return response_set_result_u8(response, HOST_PROTOCOL_RESULT_OK,
                                  (uint8_t)effective_mode);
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

int host_dispatch_handle(
    struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    uint32_t now_ms,
    struct host_protocol_frame *response,
    bool *has_response)
{
    int ret;

    if (dispatch == NULL || request == NULL || response == NULL ||
        has_response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    *has_response = false;

    ret = host_protocol_validate_frame(request);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (request->type != HOST_PROTOCOL_TYPE_REQUEST) {
        return HOST_PROTOCOL_ERR_INVALID_TYPE;
    }

    /* poll 只改变看门狗状态；超时后的电机安全停止由控制任务执行。 */
    if (dispatch->watchdog != NULL) {
        (void)host_watchdog_poll(dispatch->watchdog, now_ms);
    }

    host_protocol_frame_init(response, HOST_PROTOCOL_TYPE_RESPONSE,
                             request->sequence, request->command,
                             request->axis);

    switch (request->command) {
    case HOST_PROTOCOL_CMD_HEARTBEAT:
        if (dispatch->watchdog != NULL) {
            (void)host_watchdog_on_valid_heartbeat(dispatch->watchdog,
                                                   now_ms);
        }
        return HOST_PROTOCOL_OK;

    case HOST_PROTOCOL_CMD_CLEAR_WATCHDOG:
        if (dispatch->watchdog == NULL) {
            ret = response_set_result(response,
                                      HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
        } else {
            ret = response_set_result(response,
                                      map_watchdog_result(
                                          host_watchdog_clear(
                                              dispatch->watchdog, now_ms)));
        }
        break;

    case HOST_PROTOCOL_CMD_GET_DEVICE_INFO:
        ret = build_device_info_response(dispatch, request, response);
        break;

    case HOST_PROTOCOL_CMD_ENABLE:
    case HOST_PROTOCOL_CMD_DISABLE:
    case HOST_PROTOCOL_CMD_STOP:
        ret = handle_control_command(dispatch, request, response);
        break;

    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
        ret = handle_motion_command(dispatch, request, response);
        break;

    case HOST_PROTOCOL_CMD_STOP_ALL:
        ret = handle_stop_all(dispatch, response);
        break;

    case HOST_PROTOCOL_CMD_GET_STATUS:
        ret = build_status_response(dispatch, request->axis, response);
        break;

    case HOST_PROTOCOL_CMD_GET_MODE:
        ret = handle_get_mode(dispatch, request, response);
        break;

    case HOST_PROTOCOL_CMD_SET_MODE:
        ret = handle_set_mode(dispatch, request, response);
        break;

    default:
        ret = response_set_result(response,
                                  HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND);
        break;
    }
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    return finish_response(response, has_response);
}
