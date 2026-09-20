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

#endif /* MOTOR_ERA_H */
