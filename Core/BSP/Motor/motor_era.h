#ifndef MOTOR_ERA_H
#define MOTOR_ERA_H

#include <stdint.h>

#include "motor_base.h"
#include "motor_modbus.h"

struct modbus_bus;

struct motor_era {
    struct motor_base base;
    struct modbus_bus *bus;
    struct motor_modbus_map map;
};

int motor_era_init(struct motor_era *motor,
                   const char *name,
                   struct modbus_bus *bus,
                   uint8_t slave_id,
                   const struct motor_modbus_map *map);

#endif /* MOTOR_ERA_H */
