#include "motor_base.h"

#include <assert.h>
#include <stddef.h>

static int motor_optional_call(struct motor_base *me,
                               int (*operation)(struct motor_base *))
{
    if (me == NULL) {
        return MOTOR_ERR_INVALID;
    }

    /* Unsupported optional operations are intentionally silent no-ops. */
    if (operation == NULL) {
        return MOTOR_OK;
    }

    const int ret = operation(me);
    me->last_error = ret;
    return ret;
}

static int motor_required_call(struct motor_base *me,
                               int (*operation)(struct motor_base *),
                               const char *operation_name)
{
    if (me == NULL) {
        return MOTOR_ERR_INVALID;
    }

    assert(me->ops != NULL && operation != NULL &&
           "motor operation must be implemented");
    if (operation == NULL) {
        me->last_error = MOTOR_ERR_NOT_IMPLEMENTED;
        (void)operation_name;
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }

    const int ret = operation(me);
    me->last_error = ret;
    return ret;
}

int motor_base_init(struct motor_base *me,
                    const char *name,
                    uint8_t slave_id,
                    uint32_t capabilities,
                    const struct motor_ops *ops)
{
    if (me == NULL || name == NULL || ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    me->ops = ops;
    me->name = name;
    me->slave_id = slave_id;
    me->capabilities = capabilities;
    me->is_initialized = false;
    me->is_enabled = false;
    me->is_running = false;
    me->last_error = MOTOR_OK;
    return MOTOR_OK;
}

bool motor_has_capability(const struct motor_base *me, uint32_t capability)
{
    return me != NULL && (me->capabilities & capability) == capability;
}

int motor_init(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    const int ret = motor_optional_call(me, me->ops->init);
    if (ret == MOTOR_OK) {
        me->is_initialized = true;
    }
    return ret;
}

int motor_deinit(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    const int ret = motor_optional_call(me, me->ops->deinit);
    if (ret == MOTOR_OK) {
        me->is_initialized = false;
        me->is_enabled = false;
        me->is_running = false;
    }
    return ret;
}

int motor_reset(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }
    return motor_optional_call(me, me->ops->reset);
}

int motor_enable(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    const int ret = motor_optional_call(me, me->ops->enable);
    if (ret == MOTOR_OK && me->ops->enable != NULL) {
        me->is_enabled = true;
    }
    return ret;
}

int motor_disable(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    const int ret = motor_optional_call(me, me->ops->disable);
    if (ret == MOTOR_OK && me->ops->disable != NULL) {
        me->is_enabled = false;
    }
    return ret;
}

int motor_start(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    const int ret = motor_required_call(me, me->ops->start, "start");
    if (ret == MOTOR_OK) {
        me->is_running = true;
    }
    return ret;
}

int motor_stop(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    const int ret = motor_required_call(me, me->ops->stop, "stop");
    if (ret == MOTOR_OK) {
        me->is_running = false;
    }
    return ret;
}

int motor_set_speed(struct motor_base *me, int32_t value)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (me->ops->set_speed == NULL) {
        return MOTOR_OK;
    }
    const int ret = me->ops->set_speed(me, value);
    me->last_error = ret;
    return ret;
}

int motor_get_speed(struct motor_base *me, int32_t *value)
{
    if (me == NULL || me->ops == NULL || value == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (me->ops->get_speed == NULL) {
        return MOTOR_OK;
    }
    const int ret = me->ops->get_speed(me, value);
    me->last_error = ret;
    return ret;
}

int motor_set_mode(struct motor_base *me, uint32_t mode)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (me->ops->set_mode == NULL) {
        return MOTOR_OK;
    }
    const int ret = me->ops->set_mode(me, mode);
    me->last_error = ret;
    return ret;
}

int motor_get_mode(struct motor_base *me, uint32_t *mode)
{
    if (me == NULL || me->ops == NULL || mode == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (me->ops->get_mode == NULL) {
        return MOTOR_OK;
    }
    const int ret = me->ops->get_mode(me, mode);
    me->last_error = ret;
    return ret;
}
