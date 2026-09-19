#include "motor_stepper.h"

#include <stddef.h>
#include <string.h>

#include "common.h"
#include "modbus_bus.h"

static int motor_stepper_bus_result(int ret)
{
    switch (ret) {
    case MODBUS_BUS_OK:
        return MOTOR_OK;
    case MODBUS_BUS_ERR_TIMEOUT:
        return MOTOR_ERR_TIMEOUT;
    case MODBUS_BUS_ERR_INVALID:
        return MOTOR_ERR_INVALID;
    default:
        return MOTOR_ERR_IO;
    }
}

static int motor_stepper_write(struct motor_stepper *self,
                               uint16_t reg,
                               uint16_t value)
{
    if (reg == MOTOR_MODBUS_REG_UNMAPPED) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    return motor_stepper_bus_result(modbus_bus_write_register(
        self->bus, self->base.slave_id, reg, value));
}

static int motor_stepper_read(struct motor_stepper *self,
                              uint16_t reg,
                              uint16_t *value)
{
    if (reg == MOTOR_MODBUS_REG_UNMAPPED || value == NULL) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    return motor_stepper_bus_result(modbus_bus_read_holding(
        self->bus, self->base.slave_id, reg, value, 1U));
}

static int motor_stepper_op_init(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return modbus_bus_is_initialized(self->bus) ? MOTOR_OK
                                                 : MOTOR_ERR_NOT_INITIALIZED;
}

static int motor_stepper_op_deinit(struct motor_base *me)
{
    (void)me;
    return MOTOR_OK;
}

static int motor_stepper_op_reset(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return motor_stepper_write(self, self->map.reset_reg,
                               self->map.reset_value);
}

static int motor_stepper_op_enable(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return motor_stepper_write(self, self->map.enable_reg,
                               self->map.enable_value);
}

static int motor_stepper_op_disable(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return motor_stepper_write(self, self->map.disable_reg,
                               self->map.disable_value);
}

static int motor_stepper_op_start(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return motor_stepper_write(self, self->map.start_reg,
                               self->map.start_value);
}

static int motor_stepper_op_stop(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return motor_stepper_write(self, self->map.stop_reg,
                               self->map.stop_value);
}

static int motor_stepper_op_set_speed(struct motor_base *me, int32_t value)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    const int ret = motor_stepper_write(self, self->map.speed_set_reg,
                                        (uint16_t)value);
    if (ret == MOTOR_OK) {
        self->cached_speed = value;
    }
    return ret;
}

static int motor_stepper_op_get_speed(struct motor_base *me, int32_t *value)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint16_t raw = 0U;
    const int ret = motor_stepper_read(self, self->map.speed_get_reg, &raw);
    if (ret == MOTOR_OK) {
        self->cached_speed = (int32_t)raw;
        *value = self->cached_speed;
    }
    return ret;
}

static int motor_stepper_op_set_mode(struct motor_base *me, uint32_t mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    const int ret = motor_stepper_write(self, self->map.mode_set_reg,
                                        (uint16_t)mode);
    if (ret == MOTOR_OK) {
        self->cached_mode = mode;
    }
    return ret;
}

static int motor_stepper_op_get_mode(struct motor_base *me, uint32_t *mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint16_t raw = 0U;
    const int ret = motor_stepper_read(self, self->map.mode_get_reg, &raw);
    if (ret == MOTOR_OK) {
        self->cached_mode = (uint32_t)raw;
        *mode = self->cached_mode;
    }
    return ret;
}

static const struct motor_ops motor_stepper_ops = {
    .init = motor_stepper_op_init,
    .deinit = motor_stepper_op_deinit,
    .reset = motor_stepper_op_reset,
    .enable = motor_stepper_op_enable,
    .disable = motor_stepper_op_disable,
    .start = motor_stepper_op_start,
    .stop = motor_stepper_op_stop,
    .set_speed = motor_stepper_op_set_speed,
    .get_speed = motor_stepper_op_get_speed,
    .set_mode = motor_stepper_op_set_mode,
    .get_mode = motor_stepper_op_get_mode,
};

static uint32_t motor_stepper_capabilities(const struct motor_modbus_map *map)
{
    uint32_t capabilities = 0U;
    if (map->reset_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_RESET;
    }
    if (map->enable_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_ENABLE;
    }
    if (map->disable_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_DISABLE;
    }
    if (map->start_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_START;
    }
    if (map->stop_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_STOP;
    }
    if (map->speed_set_reg != MOTOR_MODBUS_REG_UNMAPPED ||
        map->speed_get_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_SPEED;
    }
    if (map->mode_set_reg != MOTOR_MODBUS_REG_UNMAPPED ||
        map->mode_get_reg != MOTOR_MODBUS_REG_UNMAPPED) {
        capabilities |= MOTOR_CAP_MODE;
    }
    return capabilities;
}

int motor_stepper_init(struct motor_stepper *motor,
                       const char *name,
                       struct modbus_bus *bus,
                       uint8_t slave_id,
                       const struct motor_modbus_map *map)
{
    if (motor == NULL || name == NULL || bus == NULL) {
        return MOTOR_ERR_INVALID;
    }

    (void)memset(motor, 0, sizeof(*motor));
    motor->bus = bus;
    motor->map = (struct motor_modbus_map)MOTOR_MODBUS_MAP_UNMAPPED;
    if (map != NULL) {
        motor->map = *map;
    }
    return motor_base_init(&motor->base, name, slave_id,
                           motor_stepper_capabilities(&motor->map),
                           &motor_stepper_ops);
}
