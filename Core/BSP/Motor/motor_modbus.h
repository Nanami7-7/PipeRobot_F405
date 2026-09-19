#ifndef MOTOR_MODBUS_H
#define MOTOR_MODBUS_H

#include <stdint.h>

#define MOTOR_MODBUS_REG_UNMAPPED ((uint16_t)0xFFFFU)

/* Device-specific register mapping. Unmapped entries are never accessed. */
struct motor_modbus_map {
    uint16_t reset_reg;
    uint16_t reset_value;
    uint16_t enable_reg;
    uint16_t enable_value;
    uint16_t disable_reg;
    uint16_t disable_value;
    uint16_t start_reg;
    uint16_t start_value;
    uint16_t stop_reg;
    uint16_t stop_value;
    uint16_t speed_set_reg;
    uint16_t speed_get_reg;
    uint16_t mode_set_reg;
    uint16_t mode_get_reg;
};

#define MOTOR_MODBUS_MAP_UNMAPPED \
    { \
        MOTOR_MODBUS_REG_UNMAPPED, 0U, \
        MOTOR_MODBUS_REG_UNMAPPED, 0U, \
        MOTOR_MODBUS_REG_UNMAPPED, 0U, \
        MOTOR_MODBUS_REG_UNMAPPED, 0U, \
        MOTOR_MODBUS_REG_UNMAPPED, 0U, \
        MOTOR_MODBUS_REG_UNMAPPED, \
        MOTOR_MODBUS_REG_UNMAPPED, \
        MOTOR_MODBUS_REG_UNMAPPED, \
        MOTOR_MODBUS_REG_UNMAPPED \
    }

#endif /* MOTOR_MODBUS_H */
