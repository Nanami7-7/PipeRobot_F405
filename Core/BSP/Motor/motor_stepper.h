#ifndef MOTOR_STEPPER_H
#define MOTOR_STEPPER_H

#include <stdint.h>

#include "motor_base.h"
#include "motor_modbus.h"

struct modbus_bus;

struct motor_stepper {
    struct motor_base base;
    struct modbus_bus *bus;
    struct motor_modbus_map map;
    int32_t cached_speed;
    uint32_t cached_mode;
};

int motor_stepper_init(struct motor_stepper *motor,
                       const char *name,
                       struct modbus_bus *bus,
                       uint8_t slave_id,
                       const struct motor_modbus_map *map);

#endif /* MOTOR_STEPPER_H */
