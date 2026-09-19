#ifndef MOTOR_BASE_H
#define MOTOR_BASE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct motor_base;

/** Optional capabilities advertised by a concrete motor driver. */
#define MOTOR_CAP_RESET        (1UL << 0)
#define MOTOR_CAP_ENABLE       (1UL << 1)
#define MOTOR_CAP_DISABLE      (1UL << 2)
#define MOTOR_CAP_START        (1UL << 3)
#define MOTOR_CAP_STOP         (1UL << 4)
#define MOTOR_CAP_SPEED        (1UL << 5)
#define MOTOR_CAP_MODE         (1UL << 6)

enum motor_result {
    MOTOR_OK = 0,
    MOTOR_ERR_INVALID = -1,
    MOTOR_ERR_IO = -2,
    MOTOR_ERR_TIMEOUT = -3,
    MOTOR_ERR_PROTOCOL = -4,
    MOTOR_ERR_NOT_INITIALIZED = -5,
    MOTOR_ERR_NOT_IMPLEMENTED = -6,
};

struct motor_ops {
    int (*init)(struct motor_base *me);
    int (*deinit)(struct motor_base *me);
    int (*reset)(struct motor_base *me);
    int (*enable)(struct motor_base *me);
    int (*disable)(struct motor_base *me);
    int (*start)(struct motor_base *me);
    int (*stop)(struct motor_base *me);
    int (*set_speed)(struct motor_base *me, int32_t value);
    int (*get_speed)(struct motor_base *me, int32_t *value);
    int (*set_mode)(struct motor_base *me, uint32_t mode);
    int (*get_mode)(struct motor_base *me, uint32_t *mode);
};

/** Common identity, capability and runtime state shared by all motors. */
struct motor_base {
    const struct motor_ops *ops;
    const char *name;
    uint8_t slave_id;
    uint32_t capabilities;
    bool is_initialized;
    bool is_enabled;
    bool is_running;
    int last_error;
};

int motor_base_init(struct motor_base *me,
                    const char *name,
                    uint8_t slave_id,
                    uint32_t capabilities,
                    const struct motor_ops *ops);

bool motor_has_capability(const struct motor_base *me, uint32_t capability);

int motor_init(struct motor_base *me);
int motor_deinit(struct motor_base *me);
int motor_reset(struct motor_base *me);
int motor_enable(struct motor_base *me);
int motor_disable(struct motor_base *me);
int motor_start(struct motor_base *me);
int motor_stop(struct motor_base *me);
int motor_set_speed(struct motor_base *me, int32_t value);
int motor_get_speed(struct motor_base *me, int32_t *value);
int motor_set_mode(struct motor_base *me, uint32_t mode);
int motor_get_mode(struct motor_base *me, uint32_t *mode);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BASE_H */
