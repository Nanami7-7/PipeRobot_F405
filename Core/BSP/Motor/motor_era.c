#include "motor_era.h"

#include <string.h>
#include "common.h"
#include "modbus_bus.h"

static int era_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_OK) return MOTOR_OK;
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    return MOTOR_ERR_IO;
}
static int era_write(struct motor_era *self, uint16_t reg, uint16_t value)
{
    return era_map_bus_error(modbus_bus_write_register(
        self->bus, self->base.slave_id, reg, value));
}
static int era_init_op(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return modbus_bus_is_initialized(self->bus) ? MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}
static int era_enable(struct motor_base *me)
{
    return era_write(container_of(me, struct motor_era, base), 0x01U, 1U);
}
static int era_disable(struct motor_base *me)
{
    return era_write(container_of(me, struct motor_era, base), 0x01U, 0U);
}
static int era_stop(struct motor_base *me)
{
    return era_write(container_of(me, struct motor_era, base), 0x02U, 0U);
}
static int era_status(struct motor_base *me, struct motor_status *status)
{
    (void)me;
    memset(status, 0, sizeof(*status));
    return MOTOR_OK;
}
static const struct motor_ops era_ops = {
    .init = era_init_op,
    .deinit = NULL,
    .enable = era_enable,
    .disable = era_disable,
    .stop = era_stop,
    .quick_stop = era_stop,
    .reset = NULL,
    .clear_fault = NULL,
    .get_status = era_status,
};

int motor_era_init(struct motor_era *motor, const char *name,
                   struct modbus_bus *bus, uint8_t slave_id)
{
    if (motor == NULL || name == NULL || bus == NULL) return MOTOR_ERR_INVALID;
    memset(motor, 0, sizeof(*motor));
    motor->bus = bus;
    return motor_base_init(&motor->base, name, slave_id,
                           MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE |
                           MOTOR_CAP_STOP | MOTOR_CAP_QUICK_STOP,
                           &era_ops, NULL, NULL, NULL);
}
