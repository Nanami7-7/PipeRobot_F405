/**
 * @file    motor_base.c
 * @brief   电机公共基类操作包装实现。
 *
 * 本文件不直接访问 UART 或 Modbus，只负责检查对象状态、分发 ops 回调，
 * 并在底层操作成功后更新公共软件命令影子状态。
 */
#include "motor_base.h"

#include "task.h"

/* 保存最近一次结果，便于上层在调用失败后诊断具体错误。 */
static int motor_store_result(struct motor_base *me, int ret)
{
    if (me != NULL) {
        me->last_error = ret;
    }
    return ret;
}

/*
 * 能力位和回调必须一一对应。
 * 这样可以在初始化阶段发现“声明了能力但没有实现”或“实现了但没有声明”的错误。
 */
static int motor_validate_callback_contract(
    const struct motor_ops *ops,
    const struct motor_motion_ops *motion_ops,
    const struct motor_feedback_ops *feedback_ops,
    const struct motor_config_ops *config_ops)
{
#define MOTOR_VALIDATE_GROUP_MASK(group, legal_mask) \
    do { \
        if ((group) != NULL && \
            (((group)->capability_mask & \
              ~(motor_capability_mask_t)(legal_mask)) != 0U)) { \
            return MOTOR_ERR_INVALID; \
        } \
    } while (0)

#define MOTOR_VALIDATE_PAIR(group, capability, member) \
    do { \
        const bool declared = ((group) != NULL) && \
                              (((group)->capability_mask & (capability)) != 0U); \
        const bool implemented = ((group) != NULL) && \
                                 ((group)->member != NULL); \
        if (declared != implemented) { \
            return MOTOR_ERR_INVALID; \
        } \
    } while (0)

    if (ops == NULL || ops->init == NULL) {
        return MOTOR_ERR_INVALID;
    }

    MOTOR_VALIDATE_GROUP_MASK(ops, MOTOR_CAP_CONTROL_MASK);
    MOTOR_VALIDATE_GROUP_MASK(motion_ops, MOTOR_CAP_MOTION_MASK);
    MOTOR_VALIDATE_GROUP_MASK(feedback_ops, MOTOR_CAP_FEEDBACK_MASK);
    MOTOR_VALIDATE_GROUP_MASK(config_ops, MOTOR_CAP_CONFIG_MASK);

    MOTOR_VALIDATE_PAIR(ops, MOTOR_CAP_ENABLE, enable);
    MOTOR_VALIDATE_PAIR(ops, MOTOR_CAP_DISABLE, disable);
    MOTOR_VALIDATE_PAIR(ops, MOTOR_CAP_STOP, stop);
    MOTOR_VALIDATE_PAIR(ops, MOTOR_CAP_QUICK_STOP, quick_stop);
    MOTOR_VALIDATE_PAIR(ops, MOTOR_CAP_RESET, reset);
    MOTOR_VALIDATE_PAIR(ops, MOTOR_CAP_CLEAR_FAULT, clear_fault);

    MOTOR_VALIDATE_PAIR(motion_ops, MOTOR_CAP_MOVE_RELATIVE, move_relative);
    MOTOR_VALIDATE_PAIR(motion_ops, MOTOR_CAP_MOVE_ABSOLUTE, move_absolute);
    MOTOR_VALIDATE_PAIR(motion_ops, MOTOR_CAP_SET_VELOCITY, set_velocity);
    MOTOR_VALIDATE_PAIR(motion_ops, MOTOR_CAP_SET_ACCELERATION, set_acceleration);
    MOTOR_VALIDATE_PAIR(motion_ops, MOTOR_CAP_SET_DECELERATION, set_deceleration);
    MOTOR_VALIDATE_PAIR(motion_ops, MOTOR_CAP_HOME, home);

    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_POSITION, get_position);
    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_ENCODER_POSITION, get_encoder_position);
    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_VELOCITY, get_velocity);
    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_CURRENT, get_current);
    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_TEMPERATURE, get_temperature);
    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_ALARM, get_alarm);
    MOTOR_VALIDATE_PAIR(feedback_ops, MOTOR_CAP_GET_STATUS, get_status);

    MOTOR_VALIDATE_PAIR(config_ops, MOTOR_CAP_SET_MODE, set_mode);
    MOTOR_VALIDATE_PAIR(config_ops, MOTOR_CAP_GET_MODE, get_mode);
    MOTOR_VALIDATE_PAIR(config_ops, MOTOR_CAP_SAVE_PARAMETERS, save_parameters);
    MOTOR_VALIDATE_PAIR(config_ops, MOTOR_CAP_READ_PARAMETER, read_parameter);
    MOTOR_VALIDATE_PAIR(config_ops, MOTOR_CAP_WRITE_PARAMETER, write_parameter);

#undef MOTOR_VALIDATE_PAIR
#undef MOTOR_VALIDATE_GROUP_MASK
    return MOTOR_OK;
}

/*
 * 所有公共包装函数先检查对象和初始化状态，再获取对象锁。
 * 电机对象可能在 FreeRTOS 调度器启动前初始化，此时只允许零等待获取锁。
 */
static int motor_check(struct motor_base *me)
{
    if (me == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (!me->is_constructed || me->ops == NULL || me->mutex == NULL) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    return me->is_initialized ? MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}

static int motor_lock(struct motor_base *me)
{
    TickType_t wait_ticks = 0U;

    if (me == NULL || me->mutex == NULL) {
        return MOTOR_ERR_INVALID;
    }

    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        wait_ticks = pdMS_TO_TICKS(MOTOR_OBJECT_LOCK_TIMEOUT_MS);
        if (wait_ticks == 0U) {
            wait_ticks = 1U;
        }
    }

    return xSemaphoreTake(me->mutex, wait_ticks) == pdTRUE ? MOTOR_OK : MOTOR_ERR_BUSY;
}

static void motor_unlock(struct motor_base *me)
{
    if (me != NULL && me->mutex != NULL) {
        (void)xSemaphoreGive(me->mutex);
    }
}

/* 仅初始化公共字段，不在此处访问设备；实际硬件初始化由 ops->init 完成。 */
int motor_base_init(struct motor_base *me, const char *name,
                    const struct motor_ops *ops,
                    const struct motor_motion_ops *motion_ops,
                    const struct motor_feedback_ops *feedback_ops,
                    const struct motor_config_ops *config_ops)
{
    int ret;
    motor_capability_mask_t capabilities = 0U;

    if (me == NULL || name == NULL || ops == NULL) {
        return MOTOR_ERR_INVALID;
    }
    /* 禁止在活动对象上覆盖 ops、缓存状态或 mutex，避免资源泄漏。 */
    if (me->is_constructed || me->mutex != NULL) {
        return MOTOR_ERR_BUSY;
    }

    ret = motor_validate_callback_contract(ops, motion_ops, feedback_ops,
                                           config_ops);
    if (ret != MOTOR_OK) {
        return ret;
    }

    /* 能力由各组 ops 自己声明，基类只负责汇总，避免维护两份清单。 */
    capabilities = ops->capability_mask;
    if (motion_ops != NULL) {
        capabilities |= motion_ops->capability_mask;
    }
    if (feedback_ops != NULL) {
        capabilities |= feedback_ops->capability_mask;
    }
    if (config_ops != NULL) {
        capabilities |= config_ops->capability_mask;
    }

    /* 零初始化契约和上方重复构造检查保证这里一定是首次创建锁。 */
    me->mutex = xSemaphoreCreateMutex();
    if (me->mutex == NULL) {
        return MOTOR_ERR_IO;
    }

    me->name = name;
    me->capabilities = capabilities;
    me->ops = ops;
    me->motion_ops = motion_ops;
    me->feedback_ops = feedback_ops;
    me->config_ops = config_ops;
    me->is_constructed = true;
    me->driver_init_attempted = false;
    me->is_initialized = false;
    me->commanded_enabled = false;
    me->motion_requested = false;
    me->last_error = MOTOR_OK;
    return MOTOR_OK;
}

bool motor_has_capability(const struct motor_base *me,
                          motor_capability_mask_t capability)
{
    if (me == NULL || capability == 0U || (capability & ~MOTOR_CAP_ALL) != 0U) {
        return false;
    }
    return (me->capabilities & capability) == capability;
}

/*
 * 驱动 init 失败也视为一次已尝试的启动：必须先 deinit 回滚，不能在
 * 状态不明时对同一对象直接重试 init。motor_deinit 成功后才允许重新构造。
 */
int motor_init(struct motor_base *me)
{
    int ret;
    bool locked = false;

    if (me == NULL || !me->is_constructed || me->ops == NULL ||
        me->mutex == NULL) {
        return motor_store_result(me, MOTOR_ERR_NOT_INITIALIZED);
    }

    ret = motor_lock(me);
    if (ret == MOTOR_OK) {
        locked = true;
        /* 在锁内复查，防止两个任务同时通过启动前检查。 */
        if (!me->is_constructed) {
            ret = MOTOR_ERR_NOT_INITIALIZED;
        } else if (me->is_initialized || me->driver_init_attempted) {
            ret = MOTOR_ERR_BUSY;
        } else if (me->ops->init == NULL) {
            ret = MOTOR_ERR_INVALID;
        } else {
            me->driver_init_attempted = true;
            ret = me->ops->init(me);
            if (ret == MOTOR_OK) {
                me->is_initialized = true;
            }
        }
    }

    if (locked) {
        motor_unlock(me);
    }
    return motor_store_result(me, ret);
}

/*
 * deinit 允许处理三种情况：已正常启动、init 曾失败但可能留下部分资源、
 * 以及仅完成对象构造。对象销毁必须在所有访问任务停止后进行。
 */
int motor_deinit(struct motor_base *me)
{
    int ret;
    bool locked = false;
    SemaphoreHandle_t mutex_to_delete = NULL;

    if (me == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (!me->is_constructed || me->mutex == NULL || me->ops == NULL) {
        return motor_store_result(me, MOTOR_ERR_NOT_INITIALIZED);
    }

    ret = motor_lock(me);
    if (ret == MOTOR_OK) {
        locked = true;
        if (!me->is_constructed) {
            ret = MOTOR_ERR_NOT_INITIALIZED;
        } else if (me->driver_init_attempted && me->ops->deinit != NULL) {
            ret = me->ops->deinit(me);
        }

        if (ret == MOTOR_OK) {
            me->is_initialized = false;
            me->driver_init_attempted = false;
            me->commanded_enabled = false;
            me->motion_requested = false;
            me->name = NULL;
            me->capabilities = 0U;
            me->ops = NULL;
            me->motion_ops = NULL;
            me->feedback_ops = NULL;
            me->config_ops = NULL;
            me->is_constructed = false;
            mutex_to_delete = me->mutex;
        }
    }

    if (locked) {
        motor_unlock(me);
    }

    /* 先释放锁，再销毁其句柄；生命周期约定禁止此时仍有其他使用者。 */
    if (ret == MOTOR_OK && mutex_to_delete != NULL) {
        me->mutex = NULL;
        vSemaphoreDelete(mutex_to_delete);
    }
    return motor_store_result(me, ret);
}

#define MOTOR_OP_CALL(member, arguments, success_action)                       \
    do {                                                                       \
        int ret = motor_check(me);                                             \
        bool locked = false;                                                   \
        if (ret == MOTOR_OK) {                                                 \
            ret = motor_lock(me);                                              \
            locked = ret == MOTOR_OK;                                          \
        }                                                                      \
        if (ret == MOTOR_OK) {                                                 \
            if (me->ops->member == NULL) {                                     \
                ret = MOTOR_ERR_NOT_IMPLEMENTED;                              \
            } else {                                                           \
                ret = me->ops->member arguments;                               \
                if (ret == MOTOR_OK) { success_action; }                       \
            }                                                                  \
        }                                                                      \
        if (locked) {                                                          \
            motor_unlock(me);                                                  \
        }                                                                      \
        return motor_store_result(me, ret);                                    \
    } while (0)

int motor_enable(struct motor_base *me)
{ MOTOR_OP_CALL(enable, (me), me->commanded_enabled = true); }

int motor_disable(struct motor_base *me)
{ MOTOR_OP_CALL(disable, (me), me->commanded_enabled = false; me->motion_requested = false); }

int motor_stop(struct motor_base *me)
{ MOTOR_OP_CALL(stop, (me), me->motion_requested = false); }

int motor_quick_stop(struct motor_base *me)
{ MOTOR_OP_CALL(quick_stop, (me), me->motion_requested = false); }

int motor_reset(struct motor_base *me)
{ MOTOR_OP_CALL(reset, (me), (void)0); }

int motor_clear_fault(struct motor_base *me)
{ MOTOR_OP_CALL(clear_fault, (me), (void)0); }

#undef MOTOR_OP_CALL

#define FEEDBACK_CALL(member, arguments)                                       \
    do {                                                                       \
        int ret = motor_check(me);                                             \
        bool locked = false;                                                   \
        if (ret == MOTOR_OK) {                                                 \
            ret = motor_lock(me);                                              \
            locked = ret == MOTOR_OK;                                          \
        }                                                                      \
        if (ret == MOTOR_OK) {                                                 \
            if (me->feedback_ops == NULL || me->feedback_ops->member == NULL)  \
                ret = MOTOR_ERR_NOT_IMPLEMENTED;                               \
            else                                                               \
                ret = me->feedback_ops->member arguments;                      \
        }                                                                      \
        if (locked) {                                                          \
            motor_unlock(me);                                                  \
        }                                                                      \
        return motor_store_result(me, ret);                                    \
    } while (0)

int motor_get_status(struct motor_base *me, struct motor_status *status)
{
    if (status == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_status, (me, status));
}
int motor_get_velocity(struct motor_base *me, int32_t *velocity)
{
    if (velocity == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_velocity, (me, velocity));
}
int motor_get_position(struct motor_base *me, int64_t *position)
{
    if (position == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_position, (me, position));
}
int motor_get_encoder_position(struct motor_base *me, int64_t *position)
{
    if (position == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_encoder_position, (me, position));
}
int motor_get_current(struct motor_base *me, int32_t *current)
{
    if (current == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_current, (me, current));
}
int motor_get_temperature(struct motor_base *me, int32_t *temperature)
{
    if (temperature == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_temperature, (me, temperature));
}
int motor_get_alarm(struct motor_base *me, uint32_t *alarm)
{
    if (alarm == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    FEEDBACK_CALL(get_alarm, (me, alarm));
}

#undef FEEDBACK_CALL

#define MOTION_CALL(member, arguments, mark_requested)                         \
    do {                                                                       \
        int ret = motor_check(me);                                             \
        bool locked = false;                                                   \
        if (ret == MOTOR_OK) {                                                 \
            ret = motor_lock(me);                                              \
            locked = ret == MOTOR_OK;                                          \
        }                                                                      \
        if (ret == MOTOR_OK) {                                                 \
            if (me->motion_ops == NULL || me->motion_ops->member == NULL)      \
                ret = MOTOR_ERR_NOT_IMPLEMENTED;                              \
            else {                                                             \
                ret = me->motion_ops->member arguments;                        \
                if (ret == MOTOR_OK && (mark_requested))                       \
                    me->motion_requested = true;                              \
            }                                                                  \
        }                                                                      \
        if (locked) {                                                          \
            motor_unlock(me);                                                  \
        }                                                                      \
        return motor_store_result(me, ret);                                    \
    } while (0)

int motor_move_relative(struct motor_base *me, int64_t position)
{ MOTION_CALL(move_relative, (me, position), true); }
int motor_move_relative_degrees(struct motor_base *me, int32_t degrees)
{ MOTION_CALL(move_relative_degrees, (me, degrees), true); }
int motor_move_absolute_degrees(struct motor_base *me, int32_t degrees)
{ MOTION_CALL(move_absolute_degrees, (me, degrees), true); }
int motor_move_absolute(struct motor_base *me, int64_t position)
{ MOTION_CALL(move_absolute, (me, position), true); }
int motor_set_velocity(struct motor_base *me, int32_t velocity)
{ MOTION_CALL(set_velocity, (me, velocity), false); }
int motor_set_acceleration(struct motor_base *me, uint32_t acceleration)
{ MOTION_CALL(set_acceleration, (me, acceleration), false); }
int motor_set_deceleration(struct motor_base *me, uint32_t deceleration)
{ MOTION_CALL(set_deceleration, (me, deceleration), false); }
int motor_home(struct motor_base *me)
{ MOTION_CALL(home, (me), true); }

#undef MOTION_CALL

/* 普通配置未实现时静默成功；有输出的配置读取必须严格报告未实现。 */
#define CONFIG_CALL(member, arguments)                                         \
    do {                                                                       \
        int ret = motor_check(me);                                             \
        bool locked = false;                                                   \
        if (ret == MOTOR_OK) {                                                 \
            ret = motor_lock(me);                                              \
            locked = ret == MOTOR_OK;                                          \
        }                                                                      \
        if (ret == MOTOR_OK) {                                                 \
            if (me->config_ops == NULL || me->config_ops->member == NULL)      \
                ret = MOTOR_OK;                                                \
            else                                                               \
                ret = me->config_ops->member arguments;                        \
        }                                                                      \
        if (locked) {                                                          \
            motor_unlock(me);                                                  \
        }                                                                      \
        return motor_store_result(me, ret);                                    \
    } while (0)

#define CONFIG_GET_CALL(member, arguments)                                     \
    do {                                                                       \
        int ret = motor_check(me);                                             \
        bool locked = false;                                                   \
        if (ret == MOTOR_OK) {                                                 \
            ret = motor_lock(me);                                              \
            locked = ret == MOTOR_OK;                                          \
        }                                                                      \
        if (ret == MOTOR_OK) {                                                 \
            if (me->config_ops == NULL || me->config_ops->member == NULL)      \
                ret = MOTOR_ERR_NOT_IMPLEMENTED;                              \
            else                                                               \
                ret = me->config_ops->member arguments;                        \
        }                                                                      \
        if (locked) {                                                          \
            motor_unlock(me);                                                  \
        }                                                                      \
        return motor_store_result(me, ret);                                    \
    } while (0)

int motor_set_mode(struct motor_base *me, uint32_t mode)
{ CONFIG_CALL(set_mode, (me, mode)); }
int motor_set_position(struct motor_base *me, int64_t position)
{ CONFIG_CALL(set_position, (me, position)); }
int motor_set_zero(struct motor_base *me)
{ CONFIG_CALL(set_zero, (me)); }
int motor_get_mode(struct motor_base *me, uint32_t *mode)
{
    if (mode == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    CONFIG_GET_CALL(get_mode, (me, mode));
}
int motor_save_parameters(struct motor_base *me)
{ CONFIG_CALL(save_parameters, (me)); }
int motor_read_parameter(struct motor_base *me, uint16_t address, uint32_t *value)
{
    if (value == NULL) return motor_store_result(me, MOTOR_ERR_INVALID);
    CONFIG_GET_CALL(read_parameter, (me, address, value));
}
int motor_write_parameter(struct motor_base *me, uint16_t address, uint32_t value)
{ CONFIG_CALL(write_parameter, (me, address, value)); }

#undef CONFIG_GET_CALL
#undef CONFIG_CALL

/*
 * PMC006B6 等设备扩展使用的内部锁适配函数。
 * 它们不改变公共基类接口，只把对象锁规则复用给专属扩展实现。
 */
int motor_base_lock_for_extension(struct motor_base *me)
{
    int ret = motor_check(me);
    return ret == MOTOR_OK ? motor_lock(me) : ret;
}

void motor_base_unlock_for_extension(struct motor_base *me)
{
    motor_unlock(me);
}

int motor_base_store_result_for_extension(struct motor_base *me, int ret)
{
    return motor_store_result(me, ret);
}
