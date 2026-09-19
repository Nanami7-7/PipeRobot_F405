#ifndef __MOTOR_BASE_H
#define __MOTOR_BASE_H
#include <stdint.h>
#include <stdbool.h>

struct motor_base;

struct motor_ops{
/*common operations for all motor types*/
    int (*init)(struct motor_base *me);
    int (*deinit)(struct motor_base *me);
    int (*reset)(struct motor_base *me);
    int (*enable)(struct motor_base *me);
    int (*disable)(struct motor_base *me);
    int (*start)(struct motor_base *me);
    int (*stop)(struct motor_base *me);
    int (*set_speed)(struct motor_base *me,uint8_t speed);
    int (*get_speed)(struct motor_base *me);

    int (*set_mode)(struct motor_base *me, uint8_t mode);
    int (*get_mode)(struct motor_base *me);
};

struct motor_base{
    const struct motor_ops *ops;
    const char *name;
    uint8_t speed;
    uint8_t direction;
    bool is_running;
    bool is_enabled;
    bool is_initialized;

};

int motor_base_init(struct motor_base *me, const char *name,
                  const struct motor_ops *ops);

/* 父类统一接口 - 实现在 motor_base.c, 所有子类共用 */

int motor_start(struct motor_base *me);
int motor_stop(struct motor_base *me);
int motor_set_speed(struct motor_base *me, uint8_t speed);
int motor_get_speed(struct motor_base *me);
#endif