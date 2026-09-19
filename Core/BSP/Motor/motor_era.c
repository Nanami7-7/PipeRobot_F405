#include "motor_era.h"

#include <stddef.h>
#include <string.h>

#include "common.h"
#include "modbus_bus.h"

static int motor_era_bus_result(int ret)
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

static int motor_era_write(struct motor_era *self,
                           uint16_t reg,
                           uint16_t value)
{
    if (reg == MOTOR_MODBUS_REG_UNMAPPED) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    return motor_era_bus_result(modbus_bus_write_register(
        self->bus, self->base.slave_id, reg, value));
}

static int motor_era_op_init(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return modbus_bus_is_initialized(self->bus) ? MOTOR_OK
                                                 : MOTOR_ERR_NOT_INITIALIZED;
}

static int motor_era_op_deinit(struct motor_base *me)
{
    (void)me;
    return MOTOR_OK;
}

static int motor_era_op_reset(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return motor_era_write(self, self->map.reset_reg, self->map.reset_value);
}

static int motor_era_op_enable(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return motor_era_write(self, self->map.enable_reg, self->map.enable_value);
}

static int motor_era_op_disable(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return motor_era_write(self, self->map.disable_reg, self->map.disable_value);
}

static int motor_era_op_start(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return motor_era_write(self, self->map.start_reg, self->map.start_value);
}

static int motor_era_op_stop(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return motor_era_write(self, self->map.stop_reg, self->map.stop_value);
}

/* Era motor speed/mode commands are intentionally unsupported for now. */
static const struct motor_ops motor_era_ops = {
    .init = motor_era_op_init,
    .deinit = motor_era_op_deinit,
    .reset = motor_era_op_reset,
    .enable = motor_era_op_enable,
    .disable = motor_era_op_disable,
    .start = motor_era_op_start,
    .stop = motor_era_op_stop,
    .set_speed = NULL,
    .get_speed = NULL,
    .set_mode = NULL,
    .get_mode = NULL,
};

static uint32_t motor_era_capabilities(const struct motor_modbus_map *map)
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
    return capabilities;
}

int motor_era_init(struct motor_era *motor,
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
                           motor_era_capabilities(&motor->map),
                           &motor_era_ops);
}
