#include "vehicle_drive.h"
#include <string.h>

static int callback_result(int result)
{
    return result <= MOTOR_OK && result >= MOTOR_ERR_NOT_CONFIGURED ? result : MOTOR_ERR_IO;
}
static int valid(const struct vehicle_drive *d)
{
    if (d == NULL || !d->initialized) return MOTOR_ERR_NOT_INITIALIZED;
    if (!d->config.configured || !d->config.apply || !d->config.brake || !d->config.safe ||
        d->config.channel[0].invert_direction == d->config.channel[1].invert_direction)
        return MOTOR_ERR_NOT_CONFIGURED;
    if (d->safety_inhibited) return MOTOR_ERR_BUSY;
    if (d->fault) return MOTOR_ERR_FAULT;
    if (d->watchdog_latched) return MOTOR_ERR_BUSY;
    return MOTOR_OK;
}
/* Always attempt both channels, including after a partial hardware failure. */
static int safe_both(struct vehicle_drive *d, uint32_t now)
{
    int first = MOTOR_OK;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        int r = d->config.safe ? callback_result(d->config.safe(d->config.context, ch)) : MOTOR_ERR_NOT_CONFIGURED;
        if (first == MOTOR_OK) first = r;
    }
    d->output_state = first == MOTOR_OK ? VEHICLE_DRIVE_OUTPUT_SAFE : VEHICLE_DRIVE_OUTPUT_UNKNOWN;
    if (first == MOTOR_OK) d->applied_duty_permille = 0;
    d->last_update_ms = now;
    return first;
}
static int apply_both(struct vehicle_drive *d, uint16_t duty, uint32_t now)
{
    int first = MOTOR_OK;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        uint8_t dir = d->direction;
        if (d->config.channel[ch].invert_direction)
            dir = dir == VEHICLE_DRIVE_STATE_FORWARD ? VEHICLE_DRIVE_STATE_REVERSE : VEHICLE_DRIVE_STATE_FORWARD;
        int r = duty == 0 ? callback_result(d->config.brake(d->config.context, ch)) :
            callback_result(d->config.apply(d->config.context, ch, dir, duty));
        if (first == MOTOR_OK) first = r;
        /* Do not energize a second channel after a failed drive write. */
        if (r != MOTOR_OK && duty != 0) break;
    }
    if (first != MOTOR_OK) {
        d->fault = true;
        d->target_duty_permille = 0;
        d->transition_pending = false;
        (void)safe_both(d, now);
    } else {
        if (duty == 0 && d->output_state != VEHICLE_DRIVE_OUTPUT_BRAKE)
            d->transition_at_ms = now;
        d->output_state = duty == 0 ? VEHICLE_DRIVE_OUTPUT_BRAKE : VEHICLE_DRIVE_OUTPUT_DRIVE;
        d->applied_duty_permille = duty;
        d->last_update_ms = now;
    }
    d->last_result = first;
    return first;
}
int vehicle_drive_init(struct vehicle_drive *d, const struct vehicle_drive_config *cfg, uint32_t now)
{
    if (!d || !cfg) return MOTOR_ERR_INVALID;
    struct vehicle_drive_config saved = *cfg;
    memset(d, 0, sizeof(*d));
    d->config = saved;
    d->initialized = true;
    d->target_direction = d->direction = VEHICLE_DRIVE_STATE_FORWARD;
    d->last_update_ms = now;
    d->output_state = VEHICLE_DRIVE_OUTPUT_UNKNOWN;
    if (!saved.configured) return MOTOR_OK;
    int r = safe_both(d, now);
    if (r == MOTOR_OK) r = valid(d);
    d->last_result = r;
    d->fault = r != MOTOR_OK;
    return r;
}
int vehicle_drive_set_target(struct vehicle_drive *d, uint8_t dir, uint16_t duty, uint32_t now)
{
    int r = valid(d);
    if (r != MOTOR_OK) return r;
    if ((dir != VEHICLE_DRIVE_STATE_FORWARD && dir != VEHICLE_DRIVE_STATE_REVERSE) || duty > 1000)
        return MOTOR_ERR_RANGE;
    /* A new demand may only consume time after this command was accepted. */
    if (d->target_direction != dir || d->target_duty_permille != duty) d->last_update_ms = now;
    d->target_direction = dir;
    d->target_duty_permille = duty;
    d->transition_pending = duty != 0 && dir != d->direction;
    return MOTOR_OK;
}
int vehicle_drive_stop(struct vehicle_drive *d, uint32_t now)
{
    if (d) ++d->safety_generation;
    if (!d || !d->initialized) return MOTOR_ERR_NOT_INITIALIZED;
    if (d->fault || d->watchdog_latched) {
        d->target_duty_permille = 0;
        int r = safe_both(d, now);
        d->last_result = r;
        return r;
    }
    return vehicle_drive_set_target(d, d->target_direction, 0, now);
}
int vehicle_drive_update(struct vehicle_drive *d, uint32_t now)
{
    int r = valid(d);
    if (r != MOTOR_OK) return r;
    uint32_t elapsed = now - d->last_update_ms;
    uint32_t step = elapsed >= VEHICLE_DRIVE_RAMP_FULL_SCALE_MS ? 1000 :
        elapsed * 1000 / VEHICLE_DRIVE_RAMP_FULL_SCALE_MS;
    uint16_t target = d->transition_pending ? 0 : d->target_duty_permille;
    if (d->transition_pending && d->applied_duty_permille == 0) {
        if (d->output_state != VEHICLE_DRIVE_OUTPUT_BRAKE) return apply_both(d, 0, now);
        if ((uint32_t)(now - d->transition_at_ms) >= d->config.direction_guard_ms) {
            d->direction = d->target_direction;
            d->transition_pending = false;
        }
        d->last_update_ms = now;
        return MOTOR_OK;
    }
    uint16_t next = d->applied_duty_permille;
    if (next < target) next = (uint16_t)(step >= target - next ? target : next + step);
    else if (next > target) next = (uint16_t)(step >= next - target ? target : next - step);
    if (next == d->applied_duty_permille &&
        (next != 0 || d->output_state == VEHICLE_DRIVE_OUTPUT_BRAKE)) {
        d->last_update_ms = now;
        return MOTOR_OK;
    }
    return apply_both(d, next, now);
}
int vehicle_drive_brake_now(struct vehicle_drive *d, uint32_t now)
{
    if (d) ++d->safety_generation;
    if (!d || !d->initialized) return MOTOR_ERR_NOT_INITIALIZED;
    d->target_duty_permille = 0;
    d->transition_pending = false;
    if (!d->config.configured || !d->config.brake || !d->config.safe)
        return MOTOR_ERR_NOT_CONFIGURED;
    return apply_both(d, 0, now);
}
int vehicle_drive_latch_watchdog(struct vehicle_drive *d, uint32_t now)
{
    if (d) ++d->safety_generation;
    if (!d || !d->initialized) return MOTOR_ERR_NOT_INITIALIZED;
    d->watchdog_latched = true;
    d->target_duty_permille = 0;
    d->transition_pending = false;
    if (!d->config.configured || !d->config.brake || !d->config.safe) {
        d->output_state = VEHICLE_DRIVE_OUTPUT_UNKNOWN;
        return d->last_result = MOTOR_ERR_NOT_CONFIGURED;
    }
    return apply_both(d, 0, now);
}
int vehicle_drive_clear_fault(struct vehicle_drive *d)
{
    if (!d || !d->initialized) return MOTOR_ERR_NOT_INITIALIZED;
    if (d->safety_inhibited || d->target_duty_permille != 0) return MOTOR_ERR_BUSY;
    if (!d->config.configured) return MOTOR_ERR_NOT_CONFIGURED;
    int r = safe_both(d, d->last_update_ms);
    d->last_result = r;
    if (r == MOTOR_OK) {
        d->fault = false;
        d->watchdog_latched = false;
        d->transition_pending = false;
    }
    return r;
}
int vehicle_drive_get_snapshot(const struct vehicle_drive *d, struct vehicle_drive_snapshot *s)
{
    if (!d || !s) return MOTOR_ERR_INVALID;
    if (!d->initialized) return MOTOR_ERR_NOT_INITIALIZED;
    s->target_duty_permille = d->target_duty_permille;
    s->applied_duty_permille = d->applied_duty_permille;
    s->target_direction = d->target_direction;
    s->direction = d->direction;
    s->output_state = d->output_state;
    s->fault = d->fault;
    s->watchdog_latched = d->watchdog_latched;
    return MOTOR_OK;
}
