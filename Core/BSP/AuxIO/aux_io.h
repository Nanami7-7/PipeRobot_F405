/**
 * @file aux_io.h
 * @brief Host-testable auxiliary IO state machine.
 *
 * The module owns only the two direction outputs (Q0.0/Q0.1) and the camera
 * fill light.  It deliberately does not know about the Host protocol or any
 * RTOS/HAL type.  GPIOs are supplied as small write callbacks so the same
 * state machine can be driven by a board adapter or a host-test mock.
 */
#ifndef AUX_IO_H
#define AUX_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AUX_IO_DIRECTION_DEAD_TIME_MS (100U)

enum aux_io_result {
    AUX_IO_OK = 0,
    AUX_IO_ERR_INVALID_ARGUMENT = -1,
    AUX_IO_ERR_NOT_INITIALIZED = -2,
    AUX_IO_ERR_GPIO_UNCONFIGURED = -3,
    AUX_IO_ERR_GPIO_WRITE = -4
};

enum aux_io_motion {
    AUX_IO_MOTION_STOP = 0,
    AUX_IO_MOTION_FORWARD = 1,
    AUX_IO_MOTION_REVERSE = 2
};

enum aux_io_state {
    AUX_IO_STATE_STOPPED = 0,
    AUX_IO_STATE_FORWARD = 1,
    AUX_IO_STATE_REVERSE = 2,
    AUX_IO_STATE_DEAD_TIME = 3
};

enum aux_io_gpio_state {
    AUX_IO_GPIO_UNCONFIGURED = 0,
    AUX_IO_GPIO_CONFIGURED = 1
};

/**
 * @brief GPIO output adapter.
 *
 * A GPIO is configured when write is non-NULL.  The callback must return
 * AUX_IO_OK (zero) on success; any non-zero return is reported as
 * AUX_IO_ERR_GPIO_WRITE.  The callback context is never interpreted by this
 * module and may point at a host-test mock.
 */
typedef int (*aux_io_gpio_write_fn)(void *context, bool level);

struct aux_io_gpio {
    void *context;
    aux_io_gpio_write_fn write;
};

struct aux_io_config {
    struct aux_io_gpio q0_0;
    struct aux_io_gpio q0_1;
    struct aux_io_gpio camera_light;
};

struct aux_io_status {
    bool initialized;
    enum aux_io_state state;
    enum aux_io_motion requested_motion;

    enum aux_io_gpio_state q0_0_gpio;
    enum aux_io_gpio_state q0_1_gpio;
    enum aux_io_gpio_state camera_light_gpio;

    bool q0_0_level;
    bool q0_1_level;
    bool camera_light_on;
    uint32_t dead_time_remaining_ms;
    int last_error;
};

/* The object is intentionally public so callers can allocate it statically. */
struct aux_io {
    struct aux_io_config config;
    enum aux_io_state state;
    enum aux_io_motion requested_motion;
    uint32_t dead_time_started_ms;
    bool q0_0_level;
    bool q0_1_level;
    bool camera_light_on;
    bool initialized;
    int last_error;
};

/**
 * @brief Initialize the state machine and force configured outputs low.
 *
 * A NULL config is valid and represents an entirely unconfigured board.  In
 * that case initialization succeeds, while operations needing a missing GPIO
 * return AUX_IO_ERR_GPIO_UNCONFIGURED.
 */
int aux_io_init(struct aux_io *io, const struct aux_io_config *config);

/**
 * @brief Request motion from independent forward/reverse inputs.
 *
 * Reverse has priority when both inputs are true.  A request to change from
 * one direction to the other first turns both direction outputs off and keeps
 * them off for AUX_IO_DIRECTION_DEAD_TIME_MS.  The request remains pending
 * until aux_io_update() reaches the end of that interval.
 */
int aux_io_set_motion_request(struct aux_io *io,
                              bool forward,
                              bool reverse,
                              uint32_t now_ms);

/**
 * @brief Advance the state machine using a monotonic millisecond timestamp.
 *
 * This function is intentionally deterministic and does not read a clock.
 * It is safe to call more often than needed.  Timestamp subtraction is
 * unsigned, so normal 32-bit millisecond counter wraparound is supported.
 */
int aux_io_update(struct aux_io *io, uint32_t now_ms);

/** @brief Turn the camera fill light on or off. */
int aux_io_set_camera_light(struct aux_io *io, bool on);

/**
 * @brief Copy a public status snapshot.
 *
 * now_ms is used only to calculate dead_time_remaining_ms; it does not
 * advance the state machine.  Call aux_io_update() when the pending direction
 * should actually be enabled.
 */
int aux_io_get_status(const struct aux_io *io,
                      uint32_t now_ms,
                      struct aux_io_status *status);

#ifdef __cplusplus
}
#endif

#endif /* AUX_IO_H */
