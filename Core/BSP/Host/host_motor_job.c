/**
 * @file    host_motor_job.c
 * @brief   上位机电机命令 Job 的执行器。
 */
#include "host_motor_job.h"

#include <string.h>

static bool axis_is_single(uint8_t axis)
{
    return axis >= 1U && axis <= HOST_MOTOR_JOB_AXIS_COUNT;
}

/* 该操作会不会让电机开始运动（需要参与轴 2 / 轴 3 互锁）。 */
static bool operation_starts_motion(enum host_motor_job_operation operation)
{
    switch (operation) {
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
    case HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES:
    case HOST_MOTOR_JOB_SET_VELOCITY:
        return true;
    default:
        return false;
    }
}

/*
 * 判断某轴此刻是否仍在运动。
 *
 * 以状态字的 BUSY/RUNNING 位为准，与 freertos.c 里初始化闸门使用的判据一致。
 * 速度字段不参与判断：设备可能上报上一次运动的残余速度，用它会把已经停稳
 * 的轴误判成运动中。
 *
 * 约定：
 *   - 轴未初始化（指针为 NULL）→ 判定为不运动。本固件从未向它下发过命令；
 *   - 轴不支持状态读取 → 无法判断，按不阻塞处理；
 *   - 状态读取失败 → 判定为“可能仍在运动”。轴 2/轴 3 共用机械行程，
 *     无法确认对方停稳时宁可拒绝本次运动，让上位机稍后重试。
 */
static bool motor_axis_still_moving(struct motor_base *motor)
{
    struct motor_status status;

    if (motor == NULL) {
        return false;
    }
    if (!motor_has_capability(motor, MOTOR_CAP_GET_STATUS)) {
        return false;
    }
    memset(&status, 0, sizeof(status));
    if (motor_get_status(motor, &status) != MOTOR_OK) {
        return true;
    }
    return (status.state_flags & (MOTOR_STATE_BUSY | MOTOR_STATE_RUNNING)) != 0U;
}

/*
 * 轴 2 / 轴 3 互锁。返回 MOTOR_ERR_BUSY 表示另一轴正在运动，本次运动不得下发。
 */
static int motion_interlock_check(
    const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT])
{
    uint8_t other_axis;

    if (axes == NULL || !operation_starts_motion(job->operation)) {
        return MOTOR_OK;
    }
    if (job->axis == HOST_MOTOR_JOB_INTERLOCK_AXIS_A) {
        other_axis = HOST_MOTOR_JOB_INTERLOCK_AXIS_B;
    } else if (job->axis == HOST_MOTOR_JOB_INTERLOCK_AXIS_B) {
        other_axis = HOST_MOTOR_JOB_INTERLOCK_AXIS_A;
    } else {
        return MOTOR_OK;
    }
    if (motor_axis_still_moving(axes[other_axis - 1U])) {
        return MOTOR_ERR_BUSY;
    }
    return MOTOR_OK;
}

static struct motor_base *job_axis(
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
    uint8_t axis)
{
    if (axes == NULL || !axis_is_single(axis)) {
        return NULL;
    }
    return axes[axis - 1U];
}

static bool operation_matches_command(
    enum host_motor_job_operation operation,
    uint8_t command)
{
    switch (operation) {
    case HOST_MOTOR_JOB_DEVICE_INFO:
        return command == HOST_PROTOCOL_CMD_GET_DEVICE_INFO;
    case HOST_MOTOR_JOB_HEARTBEAT:
        return command == HOST_PROTOCOL_CMD_HEARTBEAT;
    case HOST_MOTOR_JOB_CLEAR_WATCHDOG:
        return command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG;
    case HOST_MOTOR_JOB_ENABLE:
        return command == HOST_PROTOCOL_CMD_ENABLE;
    case HOST_MOTOR_JOB_DISABLE:
        return command == HOST_PROTOCOL_CMD_DISABLE;
    case HOST_MOTOR_JOB_STOP:
        return command == HOST_PROTOCOL_CMD_STOP;
    case HOST_MOTOR_JOB_STOP_ALL:
        return command == HOST_PROTOCOL_CMD_STOP_ALL;
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
        return command == HOST_PROTOCOL_CMD_MOVE_RELATIVE;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
        return command == HOST_PROTOCOL_CMD_MOVE_ABSOLUTE;
    case HOST_MOTOR_JOB_SET_VELOCITY:
        return command == HOST_PROTOCOL_CMD_SET_VELOCITY;
    case HOST_MOTOR_JOB_GET_STATUS:
        return command == HOST_PROTOCOL_CMD_GET_STATUS;
    case HOST_MOTOR_JOB_GET_MODE:
        return command == HOST_PROTOCOL_CMD_GET_MODE;
    case HOST_MOTOR_JOB_SET_MODE:
        return command == HOST_PROTOCOL_CMD_SET_MODE;
    case HOST_MOTOR_JOB_SET_POSITION:
        return command == HOST_PROTOCOL_CMD_SET_POSITION;
    case HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES:
        return command == HOST_PROTOCOL_CMD_MOVE_RELATIVE_DEGREES;
    case HOST_MOTOR_JOB_SET_ZERO:
        return command == HOST_PROTOCOL_CMD_SET_ZERO;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES:
        return command == HOST_PROTOCOL_CMD_MOVE_ABSOLUTE_DEGREES;
    case HOST_MOTOR_JOB_CLEAR_FAULT:
        return command == HOST_PROTOCOL_CMD_CLEAR_FAULT;
    case HOST_MOTOR_JOB_READ_REGISTER:
        return command == HOST_PROTOCOL_CMD_READ_REGISTER;
    case HOST_MOTOR_JOB_SET_VEHICLE: return command == HOST_PROTOCOL_CMD_SET_VEHICLE;
    case HOST_MOTOR_JOB_STOP_VEHICLE: return command == HOST_PROTOCOL_CMD_STOP_VEHICLE;
    case HOST_MOTOR_JOB_GET_VEHICLE_STATUS: return command == HOST_PROTOCOL_CMD_GET_VEHICLE_STATUS;
    case HOST_MOTOR_JOB_CLEAR_VEHICLE_FAULT: return command == HOST_PROTOCOL_CMD_CLEAR_VEHICLE_FAULT;
    case HOST_MOTOR_JOB_SET_DC_OUTPUT:
        return command == HOST_PROTOCOL_CMD_SET_DC_OUTPUT;
    case HOST_MOTOR_JOB_NONE:
    default:
        return false;
    }
}

static int job_argument_result(const struct host_motor_job *job)
{
    if (job == NULL) {
        return MOTOR_ERR_INVALID;
    }

    switch (job->operation) {
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
    case HOST_MOTOR_JOB_SET_VELOCITY:
        return MOTOR_OK;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
        /* PMC006B6 禁止绝对位置 0；YZ-AIM 允许回到绝对零点。 */
        return (job->axis != 3U && job->argument.position == 0)
                   ? MOTOR_ERR_RANGE
                   : MOTOR_OK;
    case HOST_MOTOR_JOB_SET_MODE:
        return host_motor_job_mode_is_valid(job->argument.mode)
                   ? MOTOR_OK
                   : MOTOR_ERR_RANGE;
    case HOST_MOTOR_JOB_SET_DC_OUTPUT:
        /* 不驱动模式（COAST/BRAKE）的占空比由 dc_motor 内部忽略，
         * 这里只校验取值范围，避免用户选刹车时还要手动把 duty 改 0。 */
        if (job->axis != 4U ||
            job->argument.dc_output.mode > DC_MOTOR_OUTPUT_BRAKE ||
            job->argument.dc_output.duty_permille > DC_MOTOR_MAX_DUTY_PERMILLE) {
            return MOTOR_ERR_RANGE;
        }
        return MOTOR_OK;
    default:
        return MOTOR_OK;
    }
}

static int execute_single_motor_job(
    const struct host_motor_job *job,
    struct motor_base *motor,
    struct host_motor_completion *completion)
{
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    {
        uint16_t capability_result = host_motor_job_capability_result(
            motor, job->operation);
        if (capability_result != HOST_PROTOCOL_RESULT_OK) {
            return capability_result == HOST_PROTOCOL_RESULT_NOT_INITIALIZED
                       ? MOTOR_ERR_NOT_INITIALIZED
                       : MOTOR_ERR_NOT_IMPLEMENTED;
        }
    }

    switch (job->operation) {
    case HOST_MOTOR_JOB_ENABLE:
        result = motor_enable(motor);
        break;
    case HOST_MOTOR_JOB_DISABLE:
        result = motor_disable(motor);
        break;
    case HOST_MOTOR_JOB_STOP:
        result = motor_stop(motor);
        break;
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
        result = motor_move_relative(motor, job->argument.position);
        break;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
        result = motor_move_absolute(motor, job->argument.position);
        if (result == MOTOR_OK) {
            completion->target_position = job->argument.position;
            completion->target_position_valid = true;
        }
        break;
    case HOST_MOTOR_JOB_SET_VELOCITY:
        result = motor_set_velocity(motor, job->argument.velocity);
        if (result == MOTOR_OK) {
            completion->target_velocity = job->argument.velocity;
            completion->target_velocity_valid = true;
        }
        break;
    case HOST_MOTOR_JOB_SET_POSITION:
        result = motor_set_position(motor, job->argument.position);
        break;
    case HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES:
        result = motor_move_relative_degrees(motor, job->argument.degrees);
        break;
    case HOST_MOTOR_JOB_SET_ZERO:
        result = motor_set_zero(motor);
        break;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES:
        result = motor_move_absolute_degrees(motor, job->argument.degrees);
        break;
    case HOST_MOTOR_JOB_CLEAR_FAULT:
        result = motor_clear_fault(motor);
        break;
    case HOST_MOTOR_JOB_READ_REGISTER: {
        uint8_t i;
        uint8_t count = job->argument.read_registers.count;

        if (count > HOST_MOTOR_JOB_MAX_REGISTERS) {
            count = HOST_MOTOR_JOB_MAX_REGISTERS;
        }
        completion->parameter_count = count;
        completion->parameters_valid = true;
        result = MOTOR_OK;
        for (i = 0U; i < count; ++i) {
            uint32_t value = 0U;
            int read_result = motor_read_parameter(
                motor, job->argument.read_registers.addresses[i], &value);
            completion->parameter_values[i] =
                read_result == MOTOR_OK ? (uint16_t)value : 0xFFFFU;
        }
        break;
    }
    case HOST_MOTOR_JOB_GET_STATUS:
        /* 编码器是附加字段；其失败不能覆盖主状态读取结果。 */
        completion->encoder_position = 0;
        completion->encoder_position_valid = false;
        completion->actual_position = 0;
        completion->actual_position_valid = false;
        completion->actual_velocity = 0;
        completion->actual_velocity_valid = false;
        completion->status_valid = false;
        result = motor_get_status(motor, &completion->status);
        if (result == MOTOR_OK) {
            completion->status_valid = true;
            if ((completion->status.valid_fields &
                 MOTOR_STATUS_VALID_POSITION) != 0U) {
                completion->actual_position = completion->status.position;
                completion->actual_position_valid = true;
            }
            if ((completion->status.valid_fields &
                 MOTOR_STATUS_VALID_VELOCITY) != 0U) {
                completion->actual_velocity = completion->status.velocity;
                completion->actual_velocity_valid = true;
            }
            if (motor_has_capability(motor, MOTOR_CAP_GET_ENCODER_POSITION) &&
                motor_get_encoder_position(
                    motor, &completion->encoder_position) == MOTOR_OK) {
                completion->encoder_position_valid = true;
            } else {
                /* 不支持或读取失败都不得暴露旧值或伪造有效。 */
                completion->encoder_position = 0;
                completion->encoder_position_valid = false;
            }
        }
        break;
    case HOST_MOTOR_JOB_GET_MODE:
        completion->mode = 0U;
        completion->mode_valid = false;
        result = motor_get_mode(motor, &completion->mode);
        if (result == MOTOR_OK) {
            completion->mode_valid = completion->mode <= UINT8_MAX &&
                                     host_motor_job_mode_is_valid(
                                         completion->mode);
            if (!completion->mode_valid) {
                completion->mode = 0U;
                result = MOTOR_ERR_PROTOCOL;
            }
        } else {
            completion->mode = 0U;
        }
        break;
    case HOST_MOTOR_JOB_SET_MODE:
        completion->mode = 0U;
        completion->mode_valid = false;
        result = motor_set_mode(motor, job->argument.mode);
        if (result == MOTOR_OK) {
            /* SET_MODE 的结果必须来自写入后的实际读回值。 */
            result = motor_get_mode(motor, &completion->mode);
            if (result == MOTOR_OK) {
                completion->mode_valid = completion->mode <= UINT8_MAX &&
                                         host_motor_job_mode_is_valid(
                                             completion->mode);
                if (!completion->mode_valid) {
                    completion->mode = 0U;
                    result = MOTOR_ERR_PROTOCOL;
                }
            } else {
                completion->mode = 0U;
            }
        }
        break;
    default:
        result = MOTOR_ERR_INVALID;
        break;
    }

    return result;
}

void host_motor_job_init(struct host_motor_job *job)
{
    if (job != NULL) {
        memset(job, 0, sizeof(*job));
        /* 普通协议 Job 的兼容默认值：需要命令响应。 */
        job->response_required = true;
        job->source = HOST_MOTOR_JOB_SOURCE_COMMAND;
        job->response_kind = HOST_MOTOR_JOB_RESPONSE_COMMAND;
    }
}

void host_motor_completion_init(struct host_motor_completion *completion)
{
    uint8_t axis;

    if (completion == NULL) {
        return;
    }

    memset(completion, 0, sizeof(*completion));
    completion->response_required = true;
    completion->source = HOST_MOTOR_JOB_SOURCE_COMMAND;
    completion->response_kind = HOST_MOTOR_JOB_RESPONSE_COMMAND;
    completion->motor_result = MOTOR_ERR_NOT_INITIALIZED;
    for (axis = 0U; axis < HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT; ++axis) {
        completion->stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
    }
}

motor_capability_mask_t host_motor_job_capability_for_operation(
    enum host_motor_job_operation operation)
{
    switch (operation) {
    case HOST_MOTOR_JOB_ENABLE:
        return MOTOR_CAP_ENABLE;
    case HOST_MOTOR_JOB_DISABLE:
        return MOTOR_CAP_DISABLE;
    case HOST_MOTOR_JOB_STOP:
        return MOTOR_CAP_STOP;
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
        return MOTOR_CAP_MOVE_RELATIVE;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
        return MOTOR_CAP_MOVE_ABSOLUTE;
    case HOST_MOTOR_JOB_SET_VELOCITY:
        return MOTOR_CAP_SET_VELOCITY;
    case HOST_MOTOR_JOB_GET_STATUS:
        return MOTOR_CAP_GET_STATUS;
    case HOST_MOTOR_JOB_GET_MODE:
        return MOTOR_CAP_GET_MODE;
    case HOST_MOTOR_JOB_SET_MODE:
        return MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE;
    case HOST_MOTOR_JOB_SET_POSITION:
        return MOTOR_CAP_SET_POSITION;
    case HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES:
        return MOTOR_CAP_MOVE_RELATIVE_DEGREES;
    case HOST_MOTOR_JOB_SET_ZERO:
        return MOTOR_CAP_SET_ZERO;
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES:
        return MOTOR_CAP_MOVE_ABSOLUTE_DEGREES;
    case HOST_MOTOR_JOB_CLEAR_FAULT:
        return MOTOR_CAP_CLEAR_FAULT;
    case HOST_MOTOR_JOB_READ_REGISTER:
        return MOTOR_CAP_READ_PARAMETER;
    default:
        return 0U;
    }
}

uint16_t host_motor_job_capability_result(
    const struct motor_base *motor,
    enum host_motor_job_operation operation)
{
    motor_capability_mask_t capability;

    if (motor == NULL) {
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    }

    capability = host_motor_job_capability_for_operation(operation);
    if (capability == 0U || !motor_has_capability(motor, capability)) {
        return HOST_PROTOCOL_RESULT_NOT_SUPPORTED;
    }
    return HOST_PROTOCOL_RESULT_OK;
}

bool host_motor_job_mode_is_valid(uint32_t mode)
{
    return mode == HOST_PROTOCOL_MODE_POSITION ||
           mode == HOST_PROTOCOL_MODE_VELOCITY ||
           mode == HOST_PROTOCOL_MODE_PP ||
           mode == HOST_PROTOCOL_MODE_PV;
}

uint8_t host_motor_job_operation_flags(
    enum host_motor_job_operation operation)
{
    switch (operation) {
    case HOST_MOTOR_JOB_CLEAR_WATCHDOG:
        return HOST_MOTOR_JOB_OPERATION_SAFETY;
    case HOST_MOTOR_JOB_DISABLE:
    case HOST_MOTOR_JOB_STOP:
    case HOST_MOTOR_JOB_STOP_ALL:
    case HOST_MOTOR_JOB_STOP_VEHICLE:
        return HOST_MOTOR_JOB_OPERATION_REQUIRES_MOTOR |
               HOST_MOTOR_JOB_OPERATION_SAFETY;
    case HOST_MOTOR_JOB_ENABLE:
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
    case HOST_MOTOR_JOB_SET_VELOCITY:
    case HOST_MOTOR_JOB_GET_STATUS:
    case HOST_MOTOR_JOB_GET_MODE:
    case HOST_MOTOR_JOB_SET_MODE:
    case HOST_MOTOR_JOB_SET_POSITION:
    case HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES:
    case HOST_MOTOR_JOB_SET_ZERO:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES:
    case HOST_MOTOR_JOB_CLEAR_FAULT:
    case HOST_MOTOR_JOB_READ_REGISTER:
    case HOST_MOTOR_JOB_SET_DC_OUTPUT:
    case HOST_MOTOR_JOB_SET_VEHICLE:
    case HOST_MOTOR_JOB_GET_VEHICLE_STATUS:
    case HOST_MOTOR_JOB_CLEAR_VEHICLE_FAULT:
        return HOST_MOTOR_JOB_OPERATION_REQUIRES_MOTOR;
    case HOST_MOTOR_JOB_NONE:
    case HOST_MOTOR_JOB_DEVICE_INFO:
    case HOST_MOTOR_JOB_HEARTBEAT:
    default:
        return HOST_MOTOR_JOB_OPERATION_NONE;
    }
}

bool host_motor_job_operation_requires_motor(
    enum host_motor_job_operation operation)
{
    return (host_motor_job_operation_flags(operation) &
            HOST_MOTOR_JOB_OPERATION_REQUIRES_MOTOR) != 0U;
}

bool host_motor_job_operation_is_safety(
    enum host_motor_job_operation operation)
{
    return (host_motor_job_operation_flags(operation) &
            HOST_MOTOR_JOB_OPERATION_SAFETY) != 0U;
}

uint16_t host_motor_job_map_motor_result(int motor_result)
{
    switch (motor_result) {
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
    case MOTOR_ERR_NOT_CONFIGURED:
        return HOST_PROTOCOL_RESULT_NOT_CONFIGURED;
    case MOTOR_ERR_FAULT:
        return HOST_PROTOCOL_RESULT_FAULT;
    default:
        /* 未知内部错误不能直接把负值当作协议结果码。 */
        return HOST_PROTOCOL_RESULT_COMMUNICATION;
    }
}

static bool host_motor_job_cancel_reason_is_valid(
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

uint16_t host_motor_job_cancel_reason_to_protocol_result(
    enum host_motor_job_cancel_reason reason)
{
    switch (reason) {
    case HOST_MOTOR_JOB_CANCEL_WATCHDOG:
        return HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED;
    case HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED:
    case HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED:
        return HOST_PROTOCOL_RESULT_COMMAND_CANCELLED;
    case HOST_MOTOR_JOB_CANCEL_NONE:
    default:
        /* CANCEL_NONE 不是可发布的取消结果，不能伪装成 OK。 */
        return HOST_PROTOCOL_RESULT_PROTOCOL;
    }
}

void host_motor_completion_mark_cancelled(
    struct host_motor_completion *completion,
    enum host_motor_job_cancel_reason reason)
{
    uint8_t axis;

    if (completion == NULL ||
        !host_motor_job_cancel_reason_is_valid(reason) ||
        completion->cancelled) {
        return;
    }

    completion->cancelled = true;
    completion->cancel_reason = reason;
    completion->cancel_protocol_result =
        host_motor_job_cancel_reason_to_protocol_result(reason);
    completion->protocol_result_valid = true;
    completion->protocol_result = completion->cancel_protocol_result;
    completion->motor_result = MOTOR_ERR_BUSY;

    /* 被取消的 Job 没有完成任何事务，不能暴露旧的状态、编码器、
     * 目标值或实际反馈值。 */
    memset(&completion->status, 0, sizeof(completion->status));
    completion->status_valid = false;
    completion->encoder_position = 0;
    completion->encoder_position_valid = false;
    completion->target_position = 0;
    completion->target_position_valid = false;
    completion->actual_position = 0;
    completion->actual_position_valid = false;
    completion->target_velocity = 0;
    completion->target_velocity_valid = false;
    completion->actual_velocity = 0;
    completion->actual_velocity_valid = false;
    completion->mode = 0U;
    completion->mode_valid = false;
    completion->device_info_count = 0U;
    memset(completion->device_info, 0, sizeof(completion->device_info));
    for (axis = 0U; axis < HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT; ++axis) {
        completion->stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
    }
}

int host_motor_job_execute_with_controls(
    const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
    struct dc_motor *dc, struct vehicle_drive *vehicle, uint32_t now_ms,
    struct host_motor_completion *completion)
{
    struct motor_base *motor;
    int result = MOTOR_ERR_INVALID;
    uint8_t axis;

    if (completion == NULL) {
        return MOTOR_ERR_INVALID;
    }

    host_motor_completion_init(completion);
    if (job == NULL || !job->valid) {
        /* 无效 Job 没有可供 Complete 阶段消费的业务结果。 */
        return MOTOR_ERR_INVALID;
    }

    completion->valid = true;
    completion->response_required = job->response_required;
    completion->source = job->source;
    completion->response_kind = job->response_kind;
    completion->operation = job->operation;
    completion->sequence = job->sequence;
    completion->command = job->command;
    completion->axis = job->axis;

    if (!operation_matches_command(job->operation, job->command)) {
        completion->motor_result = MOTOR_ERR_INVALID;
        return MOTOR_ERR_INVALID;
    }

    result = job_argument_result(job);
    if (result != MOTOR_OK) {
        completion->motor_result = result;
        return result;
    }

    if (job->operation == HOST_MOTOR_JOB_STOP_ALL) {
        if (job->axis != 0U) {
            completion->motor_result = MOTOR_ERR_INVALID;
            return MOTOR_ERR_INVALID;
        }
        if (vehicle != NULL) {
            completion->vehicle_stop_valid = true;
            completion->vehicle_stop_result = job->source == HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY
                ? vehicle_drive_latch_watchdog(vehicle, now_ms) : vehicle_drive_brake_now(vehicle, now_ms);
        }
        /* Local DC output goes safe before any potentially slow bus transaction. */
        completion->stop_results[3] = job->dc_stop_preexecuted ? job->dc_stop_result :
            dc == NULL ? MOTOR_ERR_NOT_CONFIGURED : dc_motor_stop(dc);
        result = completion->stop_results[3];
        for (axis = 0U; axis < HOST_MOTOR_JOB_AXIS_COUNT; ++axis) {
            motor = axes == NULL ? NULL : axes[axis];
            if (motor == NULL) {
                completion->stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
            } else if (!motor_has_capability(motor, MOTOR_CAP_STOP)) {
                completion->stop_results[axis] = MOTOR_ERR_NOT_IMPLEMENTED;
            } else {
                completion->stop_results[axis] = motor_stop(motor);
            }
            if (completion->stop_results[axis] != MOTOR_OK &&
                result == MOTOR_OK) {
                result = completion->stop_results[axis];
            }
        }
        if (completion->vehicle_stop_valid && result == MOTOR_OK)
            result = completion->vehicle_stop_result;
        completion->motor_result = result;
        return result;
    }

    if (job->operation >= HOST_MOTOR_JOB_SET_VEHICLE && job->operation <= HOST_MOTOR_JOB_CLEAR_VEHICLE_FAULT) {
        result = MOTOR_ERR_NOT_CONFIGURED;
        if (job->axis != 0) result = MOTOR_ERR_INVALID;
        else if (vehicle != NULL) {
            if (job->vehicle_generation_valid &&
                job->vehicle_generation != vehicle->safety_generation &&
                (job->operation == HOST_MOTOR_JOB_SET_VEHICLE ||
                 job->operation == HOST_MOTOR_JOB_CLEAR_VEHICLE_FAULT)) {
                host_motor_completion_mark_cancelled(completion, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
                return MOTOR_ERR_BUSY;
            }
            switch (job->operation) {
            case HOST_MOTOR_JOB_SET_VEHICLE:
                result = vehicle_drive_set_target(vehicle, job->argument.dc_output.mode,
                    job->argument.dc_output.duty_permille, now_ms); break;
            case HOST_MOTOR_JOB_STOP_VEHICLE: result = vehicle_drive_stop(vehicle, now_ms); break;
            case HOST_MOTOR_JOB_CLEAR_VEHICLE_FAULT: result = vehicle_drive_clear_fault(vehicle); break;
            case HOST_MOTOR_JOB_GET_VEHICLE_STATUS:
                result = vehicle_drive_get_snapshot(vehicle, &completion->vehicle_status);
                completion->vehicle_status_valid = result == MOTOR_OK;
                break;
            default: break;
            }
        }
        completion->motor_result = result;
        return result;
    }

    if (!host_motor_job_operation_requires_motor(job->operation)) {
        completion->motor_result = MOTOR_ERR_INVALID;
        return MOTOR_ERR_INVALID;
    }

    if (dc != NULL && job->safety_generation_valid &&
        job->safety_generation != dc_motor_generation(dc) &&
        !host_motor_job_operation_is_safety(job->operation) &&
        job->source != HOST_MOTOR_JOB_SOURCE_STATUS) {
        host_motor_completion_mark_cancelled(completion, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
        return MOTOR_ERR_BUSY;
    }
    if (job->axis == 4U) {
        result = MOTOR_ERR_NOT_CONFIGURED;
        if (dc != NULL) {
            if (job->safety_generation_valid && job->safety_generation != dc_motor_generation(dc) &&
                !host_motor_job_operation_is_safety(job->operation) && job->source != HOST_MOTOR_JOB_SOURCE_STATUS) {
                host_motor_completion_mark_cancelled(completion, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
                return MOTOR_ERR_BUSY;
            }
            switch (job->operation) {
            case HOST_MOTOR_JOB_ENABLE: result = dc_motor_enable(dc); break;
            case HOST_MOTOR_JOB_DISABLE: result = dc_motor_disable(dc); break;
            case HOST_MOTOR_JOB_STOP: result = job->dc_stop_preexecuted ? job->dc_stop_result : dc_motor_stop(dc); break;
            case HOST_MOTOR_JOB_SET_VELOCITY: result = dc_motor_set_velocity(dc, job->argument.velocity); break;
            case HOST_MOTOR_JOB_GET_STATUS:
                if (job->source != HOST_MOTOR_JOB_SOURCE_STATUS) result = MOTOR_ERR_NOT_IMPLEMENTED;
                else result = dc_motor_get_snapshot(dc, &completion->dc_status);
                break;
            case HOST_MOTOR_JOB_SET_DC_OUTPUT:
                result = dc_motor_set_output(dc,
                    (enum dc_motor_output_mode)job->argument.dc_output.mode,
                    job->argument.dc_output.duty_permille);
                break;
            default: result = MOTOR_ERR_NOT_IMPLEMENTED; break;
            }
        }
        if (job->operation == HOST_MOTOR_JOB_GET_STATUS) {
            completion->dc_status_valid = true;
            completion->dc_status.result = host_motor_job_map_motor_result(result);
        }
        completion->motor_result = result;
        return result;
    }

    if (!axis_is_single(job->axis)) {
        completion->motor_result = MOTOR_ERR_INVALID;
        return MOTOR_ERR_INVALID;
    }
    if (axes == NULL) {
        completion->motor_result = MOTOR_ERR_NOT_INITIALIZED;
        return MOTOR_ERR_NOT_INITIALIZED;
    }

    /*
     * 轴 2 与轴 3 不得同时运动。
     *
     * 命令是串行下发的，但“命令返回 OK”只代表已被驱动器接受，物理运动
     * 可能还在进行。所以在真正下发运动之前，先用状态反馈确认另一轴停稳；
     * 不满足就返回 BUSY，让上位机等待后重试，而不是让两个轴同时动起来。
     */
    result = motion_interlock_check(job, axes);
    if (result != MOTOR_OK) {
        completion->motor_result = result;
        return result;
    }

    motor = job_axis(axes, job->axis);
    result = execute_single_motor_job(job, motor, completion);
    completion->motor_result = result;
    return result;
}

int host_motor_job_execute(const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
    struct host_motor_completion *completion)
{
    return host_motor_job_execute_with_dc(job, axes, NULL, completion);
}

int host_motor_job_execute_with_dc(const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT], struct dc_motor *dc,
    struct host_motor_completion *completion)
{
    return host_motor_job_execute_with_controls(job, axes, dc, NULL,
        job ? job->received_at_ms : 0, completion);
}
