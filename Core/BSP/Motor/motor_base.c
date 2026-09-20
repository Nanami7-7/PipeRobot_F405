/**
 * @file    motor_base.c
 * @brief   电机公共基类操作包装实现。
 *
 * 本文件不直接访问 UART 或 Modbus，只负责检查对象状态、分发 ops 回调，
 * 并在底层操作成功后更新公共软件命令影子状态。
 */
#include "motor_base.h"

#include <stddef.h>

/* 保存最近一次结果，便于上层在调用失败后诊断具体错误。 */
static int motor_store_result(struct motor_base *me, int ret)
{
    if (me != NULL) {
        me->last_error = ret;
    }
    return ret;
}

/* 所有公共包装函数先检查对象和初始化状态，再调用子类实现。 */
static int motor_check(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }
    return me->is_initialized ? MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}

/* 仅初始化公共字段，不在此处访问设备；实际硬件初始化由 ops->init 完成。 */
int motor_base_init(struct motor_base *me, const char *name, uint8_t slave_id,
                    uint32_t capabilities, const struct motor_ops *ops,
                    const struct motor_motion_ops *motion_ops,
                    const struct motor_feedback_ops *feedback_ops,
                    const struct motor_config_ops *config_ops)
{
    if (me == NULL || name == NULL || ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    me->name = name;
    me->slave_id = slave_id;
    me->capabilities = capabilities;
    me->ops = ops;
    me->motion_ops = motion_ops;
    me->feedback_ops = feedback_ops;
    me->config_ops = config_ops;
    me->is_initialized = false;
    me->commanded_enabled = false;
    me->commanded_running = false;
    me->last_error = MOTOR_OK;
    return MOTOR_OK;
}

bool motor_has_capability(const struct motor_base *me, uint32_t capability)
{
    return me != NULL && (me->capabilities & capability) == capability;
}

/* 子类初始化成功后才置位 is_initialized，失败时保持未初始化状态。 */
int motor_init(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    int ret = me->ops->init != NULL ? me->ops->init(me) : MOTOR_OK;
    if (ret == MOTOR_OK) {
        me->is_initialized = true;
    }
    return motor_store_result(me, ret);
}

int motor_deinit(struct motor_base *me)
{
    if (me == NULL || me->ops == NULL) {
        return MOTOR_ERR_INVALID;
    }

    int ret = me->ops->deinit != NULL ? me->ops->deinit(me) : MOTOR_OK;
    if (ret == MOTOR_OK) {
        me->is_initialized = false;
        me->commanded_enabled = false;
        me->commanded_running = false;
    }
    return motor_store_result(me, ret);
}

int motor_enable(struct motor_base *me)
{
    int ret = motor_check(me);
    if (ret == MOTOR_OK && me->ops->enable == NULL) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = me->ops->enable(me);
    }
    if (ret == MOTOR_OK) {
        me->commanded_enabled = true;
    }
    return motor_store_result(me, ret);
}

int motor_disable(struct motor_base *me)
{
    int ret = motor_check(me);
    if (ret == MOTOR_OK && me->ops->disable == NULL) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = me->ops->disable(me);
    }
    if (ret == MOTOR_OK) {
        me->commanded_enabled = false;
        me->commanded_running = false;
    }
    return motor_store_result(me, ret);
}

int motor_stop(struct motor_base *me)
{
    int ret = motor_check(me);
    if (ret == MOTOR_OK && me->ops->stop == NULL) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = me->ops->stop(me);
    }
    if (ret == MOTOR_OK) {
        me->commanded_running = false;
    }
    return motor_store_result(me, ret);
}

int motor_quick_stop(struct motor_base *me)
{
    int ret = motor_check(me);
    if (ret == MOTOR_OK && me->ops->quick_stop == NULL) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = me->ops->quick_stop(me);
    }
    if (ret == MOTOR_OK) {
        me->commanded_running = false;
    }
    return motor_store_result(me, ret);
}

int motor_reset(struct motor_base *me)
{
    int ret = motor_check(me);
    if (ret == MOTOR_OK && me->ops->reset != NULL) {
        ret = me->ops->reset(me);
    }
    /* reset 是普通可选操作，未实现时静默成功。 */
    return motor_store_result(me, ret);
}

int motor_clear_fault(struct motor_base *me)
{
    int ret = motor_check(me);
    if (ret == MOTOR_OK && me->ops->clear_fault == NULL) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = me->ops->clear_fault(me);
    }
    return motor_store_result(me, ret);
}

/* 反馈读取必须严格报告“不支持”，不能把输出参数伪造为 0。 */
#define FEEDBACK_CALL(member, arguments) \
    do { \
        int ret = motor_check(me); \
        if (ret == MOTOR_OK && (me->feedback_ops == NULL || me->feedback_ops->member == NULL)) \
            ret = MOTOR_ERR_NOT_IMPLEMENTED; \
        if (ret == MOTOR_OK) ret = me->feedback_ops->member arguments; \
        return motor_store_result(me, ret); \
    } while (0)

int motor_get_status(struct motor_base *me, struct motor_status *status)
{
    if (status == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_status, (me, status));
}

int motor_get_velocity(struct motor_base *me, int32_t *velocity)
{
    if (velocity == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_velocity, (me, velocity));
}

int motor_get_position(struct motor_base *me, int64_t *position)
{
    if (position == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_position, (me, position));
}

int motor_get_encoder_position(struct motor_base *me, int64_t *position)
{
    if (position == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_encoder_position, (me, position));
}

int motor_get_current(struct motor_base *me, int32_t *current)
{
    if (current == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_current, (me, current));
}

int motor_get_temperature(struct motor_base *me, int32_t *temperature)
{
    if (temperature == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_temperature, (me, temperature));
}

int motor_get_alarm(struct motor_base *me, uint32_t *alarm)
{
    if (alarm == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    FEEDBACK_CALL(get_alarm, (me, alarm));
}

#undef FEEDBACK_CALL

/* 运动接口只表达运动意图，参数单位由具体设备定义。 */
#define MOTION_CALL(member, arguments) \
    do { \
        int ret = motor_check(me); \
        if (ret == MOTOR_OK && (me->motion_ops == NULL || me->motion_ops->member == NULL)) \
            ret = MOTOR_ERR_NOT_IMPLEMENTED; \
        if (ret == MOTOR_OK) ret = me->motion_ops->member arguments; \
        if (ret == MOTOR_OK) me->commanded_running = true; \
        return motor_store_result(me, ret); \
    } while (0)

int motor_move_relative(struct motor_base *me, int64_t position)
{ MOTION_CALL(move_relative, (me, position)); }
int motor_move_absolute(struct motor_base *me, int64_t position)
{ MOTION_CALL(move_absolute, (me, position)); }
int motor_set_velocity(struct motor_base *me, int32_t velocity)
{ MOTION_CALL(set_velocity, (me, velocity)); }
int motor_set_acceleration(struct motor_base *me, uint32_t acceleration)
{ MOTION_CALL(set_acceleration, (me, acceleration)); }
int motor_set_deceleration(struct motor_base *me, uint32_t deceleration)
{ MOTION_CALL(set_deceleration, (me, deceleration)); }
int motor_home(struct motor_base *me)
{ MOTION_CALL(home, (me)); }

#undef MOTION_CALL

/* 普通配置未实现时静默成功；有输出的配置读取必须严格报告未实现。 */
#define CONFIG_CALL(member, arguments) \
    do { \
        int ret = motor_check(me); \
        if (ret == MOTOR_OK && (me->config_ops == NULL || me->config_ops->member == NULL)) \
            ret = MOTOR_OK; \
        else if (ret == MOTOR_OK) ret = me->config_ops->member arguments; \
        return motor_store_result(me, ret); \
    } while (0)

#define CONFIG_GET_CALL(member, arguments) \
    do { \
        int ret = motor_check(me); \
        if (ret == MOTOR_OK && (me->config_ops == NULL || me->config_ops->member == NULL)) \
            ret = MOTOR_ERR_NOT_IMPLEMENTED; \
        if (ret == MOTOR_OK) ret = me->config_ops->member arguments; \
        return motor_store_result(me, ret); \
    } while (0)

int motor_set_mode(struct motor_base *me, uint32_t mode)
{ CONFIG_CALL(set_mode, (me, mode)); }
int motor_get_mode(struct motor_base *me, uint32_t *mode)
{
    if (mode == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    CONFIG_GET_CALL(get_mode, (me, mode));
}
int motor_save_parameters(struct motor_base *me)
{ CONFIG_CALL(save_parameters, (me)); }
int motor_read_parameter(struct motor_base *me, uint16_t address, uint32_t *value)
{
    if (value == NULL) {
        return motor_store_result(me, MOTOR_ERR_INVALID);
    }
    CONFIG_GET_CALL(read_parameter, (me, address, value));
}
int motor_write_parameter(struct motor_base *me, uint16_t address, uint32_t value)
{ CONFIG_CALL(write_parameter, (me, address, value)); }

#undef CONFIG_GET_CALL
#undef CONFIG_CALL