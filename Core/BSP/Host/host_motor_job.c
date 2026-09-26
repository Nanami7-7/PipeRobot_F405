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
    for (axis = 0U; axis < HOST_MOTOR_JOB_AXIS_COUNT; ++axis) {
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
        return HOST_MOTOR_JOB_OPERATION_REQUIRES_MOTOR |
               HOST_MOTOR_JOB_OPERATION_SAFETY;
    case HOST_MOTOR_JOB_ENABLE:
    case HOST_MOTOR_JOB_MOVE_RELATIVE:
    case HOST_MOTOR_JOB_MOVE_ABSOLUTE:
    case HOST_MOTOR_JOB_SET_VELOCITY:
    case HOST_MOTOR_JOB_GET_STATUS:
    case HOST_MOTOR_JOB_GET_MODE:
    case HOST_MOTOR_JOB_SET_MODE:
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
    for (axis = 0U; axis < HOST_MOTOR_JOB_AXIS_COUNT; ++axis) {
        completion->stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
    }
}

int host_motor_job_execute(
    const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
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
        if (axes == NULL) {
            completion->motor_result = MOTOR_ERR_NOT_INITIALIZED;
            return MOTOR_ERR_NOT_INITIALIZED;
        }

        result = MOTOR_OK;
        for (axis = 0U; axis < HOST_MOTOR_JOB_AXIS_COUNT; ++axis) {
            motor = axes[axis];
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
        completion->motor_result = result;
        return result;
    }

    if (!host_motor_job_operation_requires_motor(job->operation)) {
        completion->motor_result = MOTOR_ERR_INVALID;
        return MOTOR_ERR_INVALID;
    }

    if (!axis_is_single(job->axis)) {
        completion->motor_result = MOTOR_ERR_INVALID;
        return MOTOR_ERR_INVALID;
    }
    if (axes == NULL) {
        completion->motor_result = MOTOR_ERR_NOT_INITIALIZED;
        return MOTOR_ERR_NOT_INITIALIZED;
    }

    motor = job_axis(axes, job->axis);
    result = execute_single_motor_job(job, motor, completion);
    completion->motor_result = result;
    return result;
}
