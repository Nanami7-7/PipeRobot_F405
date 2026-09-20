#include "motor_stepper.h"

#include <string.h>
#include "common.h"
#include "modbus_bus.h"

static int stepper_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_OK) return MOTOR_OK;
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    return MOTOR_ERR_IO;
}

static int stepper_write(struct motor_stepper *self, uint16_t reg, uint16_t value)
{
    return stepper_map_bus_error(modbus_bus_write_register(
        self->bus, self->base.slave_id, reg, value));
}

static int stepper_init_op(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return modbus_bus_is_initialized(self->bus) ? MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}
static int stepper_enable(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), 0x6011U, 1U);
}
static int stepper_disable(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), 0x6011U, 0U);
}
static int stepper_stop(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), 0x6053U, 1U);
}
static int stepper_status(struct motor_base *me, struct motor_status *status)
{
    (void)me;
    memset(status, 0, sizeof(*status));
    return MOTOR_OK;
}

static const struct motor_ops stepper_ops = {
    .init = stepper_init_op,
    .deinit = NULL,
    .enable = stepper_enable,
    .disable = stepper_disable,
    .stop = stepper_stop,
    .quick_stop = stepper_stop,
    .reset = NULL,
    .clear_fault = NULL,
    .get_status = stepper_status,
};

int motor_stepper_init(struct motor_stepper *motor, const char *name,
                       struct modbus_bus *bus, uint8_t slave_id)
{
    if (motor == NULL || name == NULL || bus == NULL) return MOTOR_ERR_INVALID;
    memset(motor, 0, sizeof(*motor));
    motor->bus = bus;
    return motor_base_init(&motor->base, name, slave_id,
                           MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE |
                           MOTOR_CAP_STOP | MOTOR_CAP_QUICK_STOP,
                           &stepper_ops, NULL, NULL, NULL);
}
