/**
 * @file aux_io.c
 * @brief Auxiliary IO state machine implementation.
 */
#include "aux_io.h"

#include <string.h>

static bool gpio_is_configured(const struct aux_io_gpio *gpio)
{
    return gpio != NULL && gpio->write != NULL;
}

static int remember_error(struct aux_io *io, int result)
{
    if (io != NULL) {
        io->last_error = result;
    }
    return result;
}

static int write_gpio(struct aux_io_gpio *gpio, bool level)
{
    if (!gpio_is_configured(gpio)) {
        return AUX_IO_ERR_GPIO_UNCONFIGURED;
    }
    return gpio->write(gpio->context, level) == AUX_IO_OK
               ? AUX_IO_OK
               : AUX_IO_ERR_GPIO_WRITE;
}

static int drive_stop(struct aux_io *io, bool require_both_direction_gpios)
{
    bool have_q0_0;
    bool have_q0_1;
    int result;

    have_q0_0 = gpio_is_configured(&io->config.q0_0);
    have_q0_1 = gpio_is_configured(&io->config.q0_1);

    /* Stop is best-effort for initialization, but strict for a live command. */
    if (require_both_direction_gpios && (!have_q0_0 || !have_q0_1)) {
        if (have_q0_0) {
            result = write_gpio(&io->config.q0_0, false);
            if (result != AUX_IO_OK) {
                return result;
            }
            io->q0_0_level = false;
        }
        if (have_q0_1) {
            result = write_gpio(&io->config.q0_1, false);
            if (result != AUX_IO_OK) {
                return result;
            }
            io->q0_1_level = false;
        }
        return AUX_IO_ERR_GPIO_UNCONFIGURED;
    }

    if (have_q0_0) {
        result = write_gpio(&io->config.q0_0, false);
        if (result != AUX_IO_OK) {
            return result;
        }
        io->q0_0_level = false;
    }
    if (have_q0_1) {
        result = write_gpio(&io->config.q0_1, false);
        if (result != AUX_IO_OK) {
            return result;
        }
        io->q0_1_level = false;
    }

    return AUX_IO_OK;
}

static int drive_direction(struct aux_io *io, enum aux_io_motion motion)
{
    int result;

    if (motion != AUX_IO_MOTION_FORWARD && motion != AUX_IO_MOTION_REVERSE) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }
    if (!gpio_is_configured(&io->config.q0_0) ||
        !gpio_is_configured(&io->config.q0_1)) {
        return AUX_IO_ERR_GPIO_UNCONFIGURED;
    }

    /* Always clear both outputs before asserting either one. */
    result = drive_stop(io, true);
    if (result != AUX_IO_OK) {
        return result;
    }

    if (motion == AUX_IO_MOTION_FORWARD) {
        result = write_gpio(&io->config.q0_0, true);
        if (result == AUX_IO_OK) {
            io->q0_0_level = true;
        }
    } else {
        result = write_gpio(&io->config.q0_1, true);
        if (result == AUX_IO_OK) {
            io->q0_1_level = true;
        }
    }
    return result;
}

static bool dead_time_elapsed(const struct aux_io *io, uint32_t now_ms)
{
    return (uint32_t)(now_ms - io->dead_time_started_ms) >=
           AUX_IO_DIRECTION_DEAD_TIME_MS;
}

static int update_internal(struct aux_io *io, uint32_t now_ms)
{
    int result;

    if (io->state != AUX_IO_STATE_DEAD_TIME) {
        return AUX_IO_OK;
    }

    if (io->requested_motion == AUX_IO_MOTION_STOP) {
        result = drive_stop(io, true);
        if (result == AUX_IO_OK) {
            io->state = AUX_IO_STATE_STOPPED;
        }
        return result;
    }

    if (!dead_time_elapsed(io, now_ms)) {
        return AUX_IO_OK;
    }

    result = drive_direction(io, io->requested_motion);
    if (result == AUX_IO_OK) {
        io->state = io->requested_motion == AUX_IO_MOTION_FORWARD
                         ? AUX_IO_STATE_FORWARD
                         : AUX_IO_STATE_REVERSE;
    }
    return result;
}

int aux_io_init(struct aux_io *io, const struct aux_io_config *config)
{
    int result;

    if (io == NULL) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }

    memset(io, 0, sizeof(*io));
    if (config != NULL) {
        io->config = *config;
    }
    io->state = AUX_IO_STATE_STOPPED;
    io->requested_motion = AUX_IO_MOTION_STOP;
    io->initialized = true;
    io->last_error = AUX_IO_OK;

    result = drive_stop(io, false);
    if (result != AUX_IO_OK) {
        return remember_error(io, result);
    }

    if (gpio_is_configured(&io->config.camera_light)) {
        result = write_gpio(&io->config.camera_light, false);
        if (result != AUX_IO_OK) {
            return remember_error(io, result);
        }
    }

    return AUX_IO_OK;
}

int aux_io_set_motion_request(struct aux_io *io,
                              bool forward,
                              bool reverse,
                              uint32_t now_ms)
{
    enum aux_io_motion requested;
    int result;

    if (io == NULL) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }
    if (!io->initialized) {
        return remember_error(io, AUX_IO_ERR_NOT_INITIALIZED);
    }

    requested = reverse ? AUX_IO_MOTION_REVERSE
                        : (forward ? AUX_IO_MOTION_FORWARD
                                   : AUX_IO_MOTION_STOP);
    io->requested_motion = requested;

    if (io->state == AUX_IO_STATE_DEAD_TIME) {
        result = update_internal(io, now_ms);
        return remember_error(io, result);
    }

    if (requested == AUX_IO_MOTION_STOP) {
        if (io->state == AUX_IO_STATE_STOPPED) {
            return remember_error(io, AUX_IO_OK);
        }
        result = drive_stop(io, true);
        if (result == AUX_IO_OK) {
            io->state = AUX_IO_STATE_STOPPED;
        }
        return remember_error(io, result);
    }

    if ((requested == AUX_IO_MOTION_FORWARD &&
         io->state == AUX_IO_STATE_FORWARD) ||
        (requested == AUX_IO_MOTION_REVERSE &&
         io->state == AUX_IO_STATE_REVERSE)) {
        return remember_error(io, AUX_IO_OK);
    }

    if (io->state == AUX_IO_STATE_STOPPED) {
        result = drive_direction(io, requested);
        if (result == AUX_IO_OK) {
            io->state = requested == AUX_IO_MOTION_FORWARD
                             ? AUX_IO_STATE_FORWARD
                             : AUX_IO_STATE_REVERSE;
        }
        return remember_error(io, result);
    }

    /* The only remaining case is an active direction reversal. */
    result = drive_stop(io, true);
    if (result == AUX_IO_OK) {
        io->state = AUX_IO_STATE_DEAD_TIME;
        io->dead_time_started_ms = now_ms;
    }
    return remember_error(io, result);
}

int aux_io_update(struct aux_io *io, uint32_t now_ms)
{
    int result;

    if (io == NULL) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }
    if (!io->initialized) {
        return remember_error(io, AUX_IO_ERR_NOT_INITIALIZED);
    }

    result = update_internal(io, now_ms);
    return remember_error(io, result);
}

int aux_io_set_camera_light(struct aux_io *io, bool on)
{
    int result;

    if (io == NULL) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }
    if (!io->initialized) {
        return remember_error(io, AUX_IO_ERR_NOT_INITIALIZED);
    }
    if (!gpio_is_configured(&io->config.camera_light)) {
        return remember_error(io, AUX_IO_ERR_GPIO_UNCONFIGURED);
    }
    if (io->camera_light_on == on) {
        return remember_error(io, AUX_IO_OK);
    }

    result = write_gpio(&io->config.camera_light, on);
    if (result == AUX_IO_OK) {
        io->camera_light_on = on;
    }
    return remember_error(io, result);
}

int aux_io_get_status(const struct aux_io *io,
                      uint32_t now_ms,
                      struct aux_io_status *status)
{
    uint32_t elapsed;

    if (io == NULL || status == NULL) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }
    if (!io->initialized) {
        return AUX_IO_ERR_NOT_INITIALIZED;
    }

    memset(status, 0, sizeof(*status));
    status->initialized = io->initialized;
    status->state = io->state;
    status->requested_motion = io->requested_motion;
    status->q0_0_gpio = gpio_is_configured(&io->config.q0_0)
                            ? AUX_IO_GPIO_CONFIGURED
                            : AUX_IO_GPIO_UNCONFIGURED;
    status->q0_1_gpio = gpio_is_configured(&io->config.q0_1)
                            ? AUX_IO_GPIO_CONFIGURED
                            : AUX_IO_GPIO_UNCONFIGURED;
    status->camera_light_gpio = gpio_is_configured(&io->config.camera_light)
                                    ? AUX_IO_GPIO_CONFIGURED
                                    : AUX_IO_GPIO_UNCONFIGURED;
    status->q0_0_level = io->q0_0_level;
    status->q0_1_level = io->q0_1_level;
    status->camera_light_on = io->camera_light_on;
    status->last_error = io->last_error;

    if (io->state == AUX_IO_STATE_DEAD_TIME) {
        elapsed = (uint32_t)(now_ms - io->dead_time_started_ms);
        status->dead_time_remaining_ms = elapsed >= AUX_IO_DIRECTION_DEAD_TIME_MS
                                             ? 0U
                                             : AUX_IO_DIRECTION_DEAD_TIME_MS - elapsed;
    }

    return AUX_IO_OK;
}
