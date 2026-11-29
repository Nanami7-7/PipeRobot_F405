/**
 * Callback-only DC controller. No pin, PWM, or measured-speed binding lives here.
 *
 * config is immutable after init; init/re-init must be externally serialized.
 * With no lock callbacks the caller must serialize all access. apply must be a
 * bounded, non-reentrant output mutation: it runs under the configured lock.
 * Optional sensor callbacks may block and therefore always run outside it.
 * enabled is retained command intent; authorized is the separate restart gate.
 */
#include "dc_motor.h"
#include "host_protocol.h"

#include <string.h>

static uint16_t protocol_result(int result)
{
    switch (result) {
    case MOTOR_OK: return HOST_PROTOCOL_RESULT_OK;
    case MOTOR_ERR_INVALID: return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    case MOTOR_ERR_NOT_INITIALIZED: return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    case MOTOR_ERR_NOT_IMPLEMENTED: return HOST_PROTOCOL_RESULT_NOT_SUPPORTED;
    case MOTOR_ERR_TIMEOUT: return HOST_PROTOCOL_RESULT_TIMEOUT;
    case MOTOR_ERR_IO: return HOST_PROTOCOL_RESULT_COMMUNICATION;
    case MOTOR_ERR_PROTOCOL: return HOST_PROTOCOL_RESULT_PROTOCOL;
    case MOTOR_ERR_DEVICE: return HOST_PROTOCOL_RESULT_DEVICE_REJECTED;
    case MOTOR_ERR_BUSY: return HOST_PROTOCOL_RESULT_BUSY;
    case MOTOR_ERR_RANGE: return HOST_PROTOCOL_RESULT_RANGE;
    case MOTOR_ERR_FAULT: return HOST_PROTOCOL_RESULT_FAULT;
    case MOTOR_ERR_NOT_CONFIGURED: return HOST_PROTOCOL_RESULT_NOT_CONFIGURED;
    default: return HOST_PROTOCOL_RESULT_COMMUNICATION;
    }
}

static int callback_result(int result)
{
    /* Only motor_result values are part of the callback contract. */
    return result <= MOTOR_OK && result >= MOTOR_ERR_NOT_CONFIGURED
               ? result : MOTOR_ERR_IO;
}

static void lock_motor(struct dc_motor *motor)
{
    if (motor->config.lock != NULL && motor->config.unlock != NULL) {
        motor->config.lock(motor->config.context);
    }
}

static void unlock_motor(struct dc_motor *motor)
{
    if (motor->config.lock != NULL && motor->config.unlock != NULL) {
        motor->config.unlock(motor->config.context);
    }
}

static int ready(const struct dc_motor *motor)
{
    if (!motor->initialized) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    if (!motor->config.configured) {
        return MOTOR_ERR_NOT_CONFIGURED;
    }
    if ((motor->config.apply == NULL && motor->config.apply_output == NULL) ||
        (motor->config.apply != NULL && motor->config.max_rpm == 0U) ||
        ((motor->config.lock == NULL) != (motor->config.unlock == NULL))) {
        return MOTOR_ERR_INVALID;
    }
    return MOTOR_OK;
}

static int finish_locked(struct dc_motor *motor, int result)
{
    motor->last_result = result;
    unlock_motor(motor);
    return result;
}

static int apply_locked(struct dc_motor *motor, uint32_t rpm, bool enabled)
{
    if (motor->config.apply == NULL) {
        return MOTOR_ERR_NOT_CONFIGURED;
    }
    int result = callback_result(motor->config.apply(
        motor->config.context, rpm, enabled));

    motor->output_known = result == MOTOR_OK;
    if (result == MOTOR_OK) {
        motor->output_active = enabled && rpm != 0U;
    } else {
        /* A failed write may have partially changed hardware; do not claim off. */
        motor->authorized = false;
        motor->stop_requested = true;
    }
    return result;
}

static int apply_output_locked(struct dc_motor *motor,
                               enum dc_motor_output_mode mode,
                               uint16_t duty)
{
    int result;
    if (motor->config.apply_output == NULL) {
        return MOTOR_ERR_NOT_CONFIGURED;
    }
    result = callback_result(motor->config.apply_output(
        motor->config.context, mode, duty));
    motor->output_known = result == MOTOR_OK;
    if (result == MOTOR_OK) {
        if (duty == 0U && motor->output_active)
            motor->brake_since_ms = motor->config.now_ms ? motor->config.now_ms(motor->config.context) : 0;
        if ((mode == DC_MOTOR_OUTPUT_FORWARD || mode == DC_MOTOR_OUTPUT_REVERSE) && duty != 0)
            motor->last_drive_mode = mode;
        motor->output_mode = mode;
        motor->applied_duty_permille = duty;
        motor->output_active =
            (mode == DC_MOTOR_OUTPUT_FORWARD ||
             mode == DC_MOTOR_OUTPUT_REVERSE) && duty != 0U;
    } else {
        motor->authorized = false;
        motor->stop_requested = true;
    }
    return result;
}

static int safe_off_locked(struct dc_motor *motor, bool disable)
{
    ++motor->generation;
    motor->authorized = false;
    motor->stop_requested = true;
    motor->pending_valid = false;
    if (disable) {
        motor->enabled = false;
    }
    /* Logical enable intent survives STOP/watchdog, but the output is gated off. */
    return motor->config.apply_output != NULL
               ? apply_output_locked(motor, DC_MOTOR_OUTPUT_BRAKE, 0U)
               : apply_locked(motor, 0U, false);
}

static int fault_error_locked(struct dc_motor *, int, bool);

int dc_motor_set_output(struct dc_motor *motor, enum dc_motor_output_mode mode, uint16_t duty)
{
    uint32_t generation, fault_code = 0;
    int result;
    bool drive = mode == DC_MOTOR_OUTPUT_FORWARD || mode == DC_MOTOR_OUTPUT_REVERSE;
    if (!motor) return MOTOR_ERR_INVALID;
    if (mode < DC_MOTOR_OUTPUT_COAST || mode > DC_MOTOR_OUTPUT_BRAKE || duty > 1000)
        return MOTOR_ERR_RANGE;
    /* 不驱动模式下占空比无意义：忽略调用方传入的值，不让它变成参数错误。 */
    if (!drive) duty = 0U;
    lock_motor(motor);
    result = ready(motor);
    if (result != MOTOR_OK) return finish_locked(motor, result);
    if (!motor->config.apply_output) return finish_locked(motor, MOTOR_ERR_NOT_CONFIGURED);
    /* This bridge contract defines 00 brake and 10/01 drive only. */
    if (mode == DC_MOTOR_OUTPUT_COAST)
        return finish_locked(motor, MOTOR_ERR_NOT_IMPLEMENTED);
    /* Zero demand must not change direction before the reversal guard. */
    if (drive && duty == 0U) { mode = DC_MOTOR_OUTPUT_BRAKE; drive = false; }
    if (drive && (motor->watchdog_latched || motor->fault))
        return finish_locked(motor, MOTOR_ERR_FAULT);
    if (drive && motor->config.read_fault) {
        generation = motor->generation;
        unlock_motor(motor);
        result = callback_result(motor->config.read_fault(motor->config.context, &fault_code));
        lock_motor(motor);
        if (generation != motor->generation) return finish_locked(motor, MOTOR_ERR_BUSY);
        if (result != MOTOR_OK || fault_code != 0) {
            result = fault_error_locked(motor, result != MOTOR_OK ? result : MOTOR_ERR_FAULT,
                                        result == MOTOR_OK && fault_code != 0);
            return finish_locked(motor, result);
        }
    }
    if (drive && duty != 0 && motor->last_drive_mode != DC_MOTOR_OUTPUT_COAST &&
        mode != motor->last_drive_mode) {
        uint32_t guard = motor->config.direction_guard_ms ? motor->config.direction_guard_ms : 100;
        /* 反向请求：先刹车，把真正的反向动作挂起，由 dc_motor_update()
         * 在 guard 时间到之后执行。这样上位机一条命令就能换向，
         * 又不会让 H 桥在电机还在转的时候直接反接。 */
        if (!motor->config.now_ms) return finish_locked(motor, MOTOR_ERR_NOT_CONFIGURED);
        if (motor->output_active || !motor->output_known ||
            motor->output_mode != DC_MOTOR_OUTPUT_BRAKE ||
            (uint32_t)(motor->config.now_ms(motor->config.context) -
                       motor->brake_since_ms) < guard) {
            result = apply_output_locked(motor, DC_MOTOR_OUTPUT_BRAKE, 0U);
            if (result != MOTOR_OK) {
                result = fault_error_locked(motor, result, true);
                return finish_locked(motor, result);
            }
            motor->pending_mode = mode;
            motor->pending_duty_permille = duty;
            motor->pending_valid = true;
            ++motor->generation;
            return finish_locked(motor, MOTOR_OK);
        }
    }
    ++motor->generation;
    motor->enabled = drive;
    motor->authorized = drive;
    motor->stop_requested = !drive;
    result = apply_output_locked(motor, mode, duty);
    if (result != MOTOR_OK && result != MOTOR_ERR_NOT_IMPLEMENTED)
        result = fault_error_locked(motor, result, true);
    return finish_locked(motor, result);
}

int dc_motor_update(struct dc_motor *motor, uint32_t now_ms)
{
    enum dc_motor_output_mode mode;
    uint16_t duty;
    uint32_t guard;
    int result;

    if (motor == NULL) return MOTOR_ERR_INVALID;
    lock_motor(motor);
    if (!motor->initialized) return finish_locked(motor, MOTOR_ERR_NOT_INITIALIZED);
    if (!motor->pending_valid) return finish_locked(motor, MOTOR_OK);
    /* 故障/锁存期间不再执行挂起的反向，要求上位机重新下发。 */
    if (motor->fault || motor->watchdog_latched) {
        motor->pending_valid = false;
        return finish_locked(motor, MOTOR_OK);
    }
    guard = motor->config.direction_guard_ms ? motor->config.direction_guard_ms : 100U;
    if (!motor->output_known || motor->output_mode != DC_MOTOR_OUTPUT_BRAKE ||
        (uint32_t)(now_ms - motor->brake_since_ms) < guard) {
        return finish_locked(motor, MOTOR_OK);
    }
    mode = motor->pending_mode;
    duty = motor->pending_duty_permille;
    motor->pending_valid = false;
    ++motor->generation;
    motor->enabled = true;
    motor->authorized = true;
    motor->stop_requested = false;
    result = apply_output_locked(motor, mode, duty);
    if (result != MOTOR_OK && result != MOTOR_ERR_NOT_IMPLEMENTED)
        result = fault_error_locked(motor, result, true);
    return finish_locked(motor, result);
}

static int fault_error_locked(struct dc_motor *motor, int result, bool fault)
{
    int stop_result;
    bool new_fault = fault && !motor->fault;

    if (fault) {
        motor->fault = true;
    }
    if (motor->authorized || !motor->output_known || motor->output_active) {
        stop_result = safe_off_locked(motor, false);
        if (stop_result != MOTOR_OK) {
            return stop_result;
        }
    } else if (new_fault) {
        /* Even while already off, a newly observed fault must invalidate an
         * ENABLE whose unlocked sensor read is still in flight. */
        ++motor->generation;
        motor->authorized = false;
        motor->stop_requested = true;
    }
    return result;
}

int dc_motor_init(struct dc_motor *motor, const struct dc_motor_config *config)
{
    struct dc_motor_config saved_config = {0};
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    /* Copy first so a sequential re-init with &motor->config is also safe. */
    if (config != NULL) {
        saved_config = *config;
    }
    memset(motor, 0, sizeof(*motor));
    motor->config = saved_config;
    motor->initialized = true;
    motor->stop_requested = true;
    result = ready(motor);
    if (result != MOTOR_OK) {
        motor->last_result = result;
        return result;
    }

    lock_motor(motor);
    result = motor->config.apply_output != NULL
                 ? apply_output_locked(motor, DC_MOTOR_OUTPUT_BRAKE, 0U)
                 : apply_locked(motor, 0U, false);
    return finish_locked(motor, result);
}

int dc_motor_set_velocity(struct dc_motor *motor, int32_t rpm)
{
    uint32_t generation;
    uint32_t fault_code = 0U;
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    lock_motor(motor);
    result = ready(motor);
    if (result != MOTOR_OK) {
        return finish_locked(motor, result);
    }
    if (motor->config.apply_output != NULL) {
        return finish_locked(motor, MOTOR_ERR_NOT_IMPLEMENTED);
    }
    if (rpm < 0 || (uint32_t)rpm > motor->config.max_rpm) {
        return finish_locked(motor, MOTOR_ERR_RANGE);
    }
    if (motor->enabled && motor->authorized && rpm != 0 &&
        motor->config.read_fault != NULL) {
        generation = motor->generation;
        unlock_motor(motor);
        result = callback_result(motor->config.read_fault(
            motor->config.context, &fault_code));
        lock_motor(motor);
        /* A safety command during the read must win over this older command. */
        if (generation != motor->generation) {
            return finish_locked(motor, MOTOR_ERR_BUSY);
        }
        if (result != MOTOR_OK || fault_code != 0U) {
            result = fault_error_locked(motor,
                result != MOTOR_OK ? result : MOTOR_ERR_FAULT,
                result == MOTOR_OK && fault_code != 0U);
            return finish_locked(motor, result);
        }
        motor->fault = false;
    }

    motor->target_rpm = (uint32_t)rpm;
    motor->target_valid = true;
    if (motor->enabled && motor->authorized) {
        if (motor->watchdog_latched || motor->fault) {
            result = fault_error_locked(motor, MOTOR_ERR_FAULT, motor->fault);
        } else {
            /* SET0 is a zero demand, not STOP: keep the restart authorization. */
            result = apply_locked(motor, motor->target_rpm, true);
            if (result != MOTOR_OK) {
                ++motor->generation;
            }
        }
    } else {
        /* Staging a target never enables output or cancels a prior STOP. */
        result = MOTOR_OK;
    }
    return finish_locked(motor, result);
}

int dc_motor_enable(struct dc_motor *motor)
{
    uint32_t generation;
    uint32_t fault_code = 0U;
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    lock_motor(motor);
    result = ready(motor);
    if (result != MOTOR_OK) {
        return finish_locked(motor, result);
    }
    if (motor->config.apply_output != NULL) {
        return finish_locked(motor, MOTOR_ERR_NOT_IMPLEMENTED);
    }
    if (!motor->target_valid) {
        return finish_locked(motor, MOTOR_ERR_INVALID);
    }
    if (motor->target_rpm == 0U ||
        motor->target_rpm > motor->config.max_rpm) {
        return finish_locked(motor, MOTOR_ERR_RANGE);
    }
    if (motor->watchdog_latched) {
        return finish_locked(motor, MOTOR_ERR_FAULT);
    }

    if (motor->config.read_fault != NULL) {
        generation = motor->generation;
        unlock_motor(motor);
        result = callback_result(motor->config.read_fault(
            motor->config.context, &fault_code));
        lock_motor(motor);
        if (generation != motor->generation) {
            return finish_locked(motor, MOTOR_ERR_BUSY);
        }
        if (result != MOTOR_OK || fault_code != 0U) {
            result = fault_error_locked(motor,
                result != MOTOR_OK ? result : MOTOR_ERR_FAULT,
                result == MOTOR_OK && fault_code != 0U);
            return finish_locked(motor, result);
        }
        motor->fault = false;
    }
    if (motor->fault) {
        return finish_locked(motor, MOTOR_ERR_FAULT);
    }
    /* SET may have changed the target while the optional reader ran. */
    if (!motor->target_valid || motor->target_rpm == 0U ||
        motor->target_rpm > motor->config.max_rpm) {
        return finish_locked(motor, MOTOR_ERR_RANGE);
    }

    result = apply_locked(motor, motor->target_rpm, true);
    if (result == MOTOR_OK) {
        motor->enabled = true;
        motor->authorized = true;
        motor->stop_requested = false;
    } else {
        ++motor->generation;
    }
    return finish_locked(motor, result);
}

int dc_motor_stop(struct dc_motor *motor)
{
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    lock_motor(motor);
    result = ready(motor);
    if (result == MOTOR_OK) {
        result = safe_off_locked(motor, false);
    }
    return finish_locked(motor, result);
}

int dc_motor_disable(struct dc_motor *motor)
{
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    lock_motor(motor);
    result = ready(motor);
    if (result == MOTOR_OK) {
        result = safe_off_locked(motor, true);
    }
    return finish_locked(motor, result);
}

int dc_motor_latch_watchdog(struct dc_motor *motor)
{
    int result;

    if (motor == NULL) {
        return MOTOR_ERR_INVALID;
    }
    lock_motor(motor);
    result = ready(motor);
    if (result == MOTOR_OK) {
        if (!motor->watchdog_latched || !motor->output_known ||
            motor->output_active || motor->authorized) {
            motor->watchdog_latched = true;
            result = safe_off_locked(motor, false);
        }
        /* Repeated latches do not duplicate an already confirmed safe-off.
         * Failed safe-off remains retryable, and each attempt fences jobs. */
    }
    return finish_locked(motor, result);
}

void dc_motor_clear_watchdog(struct dc_motor *motor)
{
    if (motor != NULL) {
        lock_motor(motor);
        motor->watchdog_latched = false;
        /* Never restore authorization, change output, or hide an apply error. */
        unlock_motor(motor);
    }
}

uint32_t dc_motor_generation(struct dc_motor *motor)
{
    uint32_t generation = 0U;

    if (motor != NULL) {
        lock_motor(motor);
        generation = motor->generation;
        unlock_motor(motor);
    }
    return generation;
}

static int snapshot_result_locked(const struct dc_motor *motor)
{
    int result = ready(motor);

    if (result == MOTOR_OK) {
        result = motor->last_result;
        if (result == MOTOR_OK && !motor->output_known) {
            /* A successful target-only SET cannot repair an unknown output. */
            result = MOTOR_ERR_IO;
        }
    }
    return result;
}

int dc_motor_get_snapshot(struct dc_motor *motor,
                          struct dc_motor_snapshot *snapshot)
{
    uint32_t generation;
    uint32_t voltage = 0U;
    uint32_t fault_code = 0U;
    bool voltage_valid = false;
    bool fault_valid = false;
    int result;

    if (snapshot == NULL) {
        return MOTOR_ERR_INVALID;
    }
    memset(snapshot, 0, sizeof(*snapshot));
    if (motor == NULL) {
        snapshot->result = protocol_result(MOTOR_ERR_INVALID);
        return MOTOR_ERR_INVALID;
    }

    lock_motor(motor);
    result = snapshot_result_locked(motor);
    if (result != MOTOR_OK) {
        snapshot->result = protocol_result(result);
        unlock_motor(motor);
        return result;
    }
    generation = motor->generation;
    unlock_motor(motor);

    if (motor->config.read_voltage != NULL) {
        voltage_valid = motor->config.read_voltage(
            motor->config.context, &voltage) == MOTOR_OK;
    }
    if (motor->config.read_fault != NULL) {
        fault_valid = motor->config.read_fault(
            motor->config.context, &fault_code) == MOTOR_OK;
    }

    lock_motor(motor);
    result = snapshot_result_locked(motor);
    if (generation != motor->generation) {
        /* Do not publish pre-stop samples as if they belonged to current state. */
        voltage_valid = false;
        fault_valid = false;
    }
    if (result == MOTOR_OK && fault_valid) {
        if (fault_code != 0U) {
            result = fault_error_locked(motor, MOTOR_ERR_FAULT, true);
            motor->last_result = result;
        } else {
            motor->fault = false;
        }
    }
    snapshot->result = protocol_result(result);
    if (result == MOTOR_OK) {
        snapshot->state_valid = DC_MOTOR_STATE_MASK;
        if (motor->enabled) snapshot->state_flags |= DC_MOTOR_STATE_ENABLED;
        if (motor->output_active)
            snapshot->state_flags |= DC_MOTOR_STATE_OUTPUT_ACTIVE;
        if (motor->stop_requested)
            snapshot->state_flags |= DC_MOTOR_STATE_STOP_REQUESTED;
        if (motor->watchdog_latched)
            snapshot->state_flags |= DC_MOTOR_STATE_WATCHDOG;
        if (fault_valid) {
            snapshot->valid_fields |= DC_MOTOR_VALID_FAULT;
            snapshot->fault_code = fault_code;
            if (motor->fault) snapshot->state_flags |= DC_MOTOR_STATE_FAULT;
        }
        if (motor->config.apply_output != NULL) {
            snapshot->output_mode = (uint8_t)motor->output_mode;
            snapshot->applied_duty_permille = motor->applied_duty_permille;
        }
        if (motor->config.apply_output == NULL && motor->target_valid) {
            snapshot->valid_fields |= DC_MOTOR_VALID_TARGET;
            snapshot->target_rpm = motor->target_rpm;
        }
        if (voltage_valid) {
            snapshot->valid_fields |= DC_MOTOR_VALID_VOLTAGE;
            snapshot->voltage_mV = voltage;
        }
    }
    unlock_motor(motor);
    return result;
}
