#ifndef MOTOR_ERA_H
#define MOTOR_ERA_H

#include <stdint.h>
#include "motor_base.h"

struct modbus_bus;

struct motor_era {
    struct motor_base base;
    struct modbus_bus *bus;
    int32_t cached_velocity;
    int32_t cached_position;
    uint32_t cached_special_function;
};

int motor_era_init(struct motor_era *motor, const char *name,
                   struct modbus_bus *bus, uint8_t slave_id);

/* 时代电机专用功能：参数仍使用手册规定的设备原生值。 */
int motor_era_set_special_function(struct motor_era *motor, uint32_t function);
int motor_era_set_multiturn_zero(struct motor_era *motor);
int motor_era_send_relative_position(struct motor_era *motor, int32_t position);
int motor_era_send_absolute_position(struct motor_era *motor, int32_t position);

#endif /* MOTOR_ERA_H */
