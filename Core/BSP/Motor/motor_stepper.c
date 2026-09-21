/**
 * @file    motor_stepper.c
 * @brief   PMC006B6 步进电机的原生运动与反馈实现。
 *
 * 位置使用控制器原生位置计数，速度使用 pps 等手册定义的设备原生单位。
 * 所有通信均通过 modbus_bus 完成，驱动层不直接操作 UART。
 */
#include "motor_stepper.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "common.h"
#include "modbus_bus.h"

/* PMC006B6 的地址使用手册中的对象字典地址，底层单位保持 steps/pps。 */
#define PMC_REG_ERROR             ((uint16_t)0x6000U)
#define PMC_REG_STATE             ((uint16_t)0x6001U)
#define PMC_REG_DIRECTION        ((uint16_t)0x6002U)
#define PMC_REG_VELOCITY         ((uint16_t)0x6003U)
#define PMC_REG_RELATIVE_POSITION ((uint16_t)0x6005U)
#define PMC_REG_MODE             ((uint16_t)0x6007U)
#define PMC_REG_ACCELERATION     ((uint16_t)0x600aU)
#define PMC_REG_DECELERATION     ((uint16_t)0x600bU)
#define PMC_REG_MOTOR_POSITION  ((uint16_t)0x600eU)
#define PMC_REG_ENABLE           ((uint16_t)0x6011U)
#define PMC_REG_ABSOLUTE_POSITION ((uint16_t)0x6044U)
#define PMC_REG_HALT             ((uint16_t)0x6053U)
#define PMC_REG_ENCODER_POSITION ((uint16_t)0x6089U)
#define PMC_REG_REALTIME_SPEED   ((uint16_t)0x607fU)
#define PMC_REG_SAVE             ((uint16_t)0x200fU)

static const struct motor_register32 s_pmc_velocity = { PMC_REG_VELOCITY, PMC_REG_VELOCITY + 1U };
static const struct motor_register32 s_pmc_relative_position = { PMC_REG_RELATIVE_POSITION, PMC_REG_RELATIVE_POSITION + 1U };
static const struct motor_register32 s_pmc_absolute_position = { PMC_REG_ABSOLUTE_POSITION, PMC_REG_ABSOLUTE_POSITION + 1U };
static const struct motor_register32 s_pmc_motor_position = { PMC_REG_MOTOR_POSITION, PMC_REG_MOTOR_POSITION + 1U };
static const struct motor_register32 s_pmc_encoder_position = { PMC_REG_ENCODER_POSITION, PMC_REG_ENCODER_POSITION + 1U };
static const struct motor_register32 s_pmc_realtime_speed = { PMC_REG_REALTIME_SPEED, PMC_REG_REALTIME_SPEED + 1U };

/* 把总线错误转换为电机公共错误，避免上层依赖 libmodbus 的 errno。 */
static int stepper_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_OK) return MOTOR_OK;
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    if (ret == MODBUS_BUS_ERR_PROTOCOL) return MOTOR_ERR_PROTOCOL;
    if (ret == MODBUS_BUS_ERR_DEVICE) return MOTOR_ERR_DEVICE;
    return MOTOR_ERR_IO;
}
static int stepper_write(struct motor_stepper *self, uint16_t reg, uint16_t value)
{
    return stepper_map_bus_error(modbus_bus_write_register(self->endpoint.bus, self->endpoint.slave_id, reg, value));
}
static int stepper_read(struct motor_stepper *self, uint16_t reg, uint16_t *value)
{
    return stepper_map_bus_error(modbus_bus_read_holding(self->endpoint.bus, self->endpoint.slave_id, reg, value, 1U));
}
/* PMC006B6 的 32 位量按显式高低字地址写入，避免依赖内存字节序。 */
static int stepper_write_s32(struct motor_stepper *self, const struct motor_register32 *map, int32_t value)
{
    uint16_t words[2];
    motor_modbus_s32_to_words(value, &words[0], &words[1]);
    return stepper_map_bus_error(modbus_bus_write_registers(self->endpoint.bus, self->endpoint.slave_id,
                                                             map->high_reg, words, 2U));
}
static int stepper_write_u32(struct motor_stepper *self, const struct motor_register32 *map, uint32_t value)
{
    uint16_t words[2];
    motor_modbus_u32_to_words(value, &words[0], &words[1]);
    return stepper_map_bus_error(modbus_bus_write_registers(self->endpoint.bus, self->endpoint.slave_id,
                                                             map->high_reg, words, 2U));
}
/* 只有读取成功后才更新调用者输出和驱动缓存。 */
static int stepper_read_s32(struct motor_stepper *self, const struct motor_register32 *map, int32_t *value)
{
    uint16_t words[2];
    int ret = stepper_map_bus_error(modbus_bus_read_holding(self->endpoint.bus, self->endpoint.slave_id,
                                                             map->high_reg, words, 2U));
    if (ret == MOTOR_OK) *value = motor_modbus_s32_from_words(words[0], words[1]);
    return ret;
}
static int stepper_check_ready(struct motor_stepper *self)
{
    uint16_t state = 0U;
    int ret = stepper_read(self, PMC_REG_STATE, &state);
    if (ret != MOTOR_OK) return ret;
    /* 手册定义控制器忙状态时不能修改运动参数。 */
    return (state & (1U << 3)) != 0U ? MOTOR_ERR_BUSY : MOTOR_OK;
}
static int stepper_check_i32(int64_t value, int32_t *out)
{
    if (value < INT32_MIN || value > INT32_MAX || out == NULL) return MOTOR_ERR_RANGE;
    *out = (int32_t)value;
    return MOTOR_OK;
}

/*
 * PMC006B6 的相对位移寄存器是无符号 32 位数，方向由 0x6002 单独指定。
 * 公共接口仍允许用带符号位置表达正反方向，因此这里把符号拆成方向和绝对值。
 */
static int stepper_check_relative(int64_t position, uint32_t *magnitude, uint16_t *direction)
{
    uint64_t absolute_value;

    if (magnitude == NULL || direction == NULL || position == 0) return MOTOR_ERR_RANGE;
    if (position > 0) {
        absolute_value = (uint64_t)position;
        *direction = 1U; /* 手册：1 为正向，0 为反向。 */
    } else {
        /* 这样计算可以安全处理 INT64_MIN，避免直接取负溢出。 */
        absolute_value = (uint64_t)(-(position + 1)) + 1ULL;
        *direction = 0U;
    }
    if (absolute_value > UINT32_MAX) return MOTOR_ERR_RANGE;
    *magnitude = (uint32_t)absolute_value;
    return MOTOR_OK;
}

static int stepper_mode_is_valid(uint32_t mode)
{
    /* PMC006B6 仅定义 0、1、4、5 四种工作模式。 */
    return mode == 0U || mode == 1U || mode == 4U || mode == 5U;
}

/* ops 回调只检查共享总线；公共状态由 motor_base 包装函数维护。 */
static int stepper_init_op(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return modbus_bus_is_initialized(self->endpoint.bus) ? MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}
static int stepper_enable(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), PMC_REG_ENABLE, 1U);
}
static int stepper_disable(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), PMC_REG_ENABLE, 0U);
}
static int stepper_stop(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), PMC_REG_HALT, 1U);
}
static int stepper_clear_fault(struct motor_base *me)
{
    /* 手册规定向 0x6000 写 0xFF 清除全部错误位，写 0 无清除语义。 */
    return stepper_write(container_of(me, struct motor_stepper, base), PMC_REG_ERROR, 0xffU);
}
static int stepper_get_alarm(struct motor_base *me, uint32_t *alarm)
{
    uint16_t raw;
    int ret = stepper_read(container_of(me, struct motor_stepper, base), PMC_REG_ERROR, &raw);
    if (ret == MOTOR_OK) *alarm = raw;
    return ret;
}
static int stepper_status(struct motor_base *me, struct motor_status *status)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    struct motor_status next;
    uint16_t alarm = 0U;
    uint16_t state = 0U;
    uint16_t enable = 0U;
    int32_t position = 0;
    int32_t velocity = 0;
    int ret;
    memset(&next, 0, sizeof(next));
    ret = stepper_read(self, PMC_REG_ERROR, &alarm); if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_STATE, &state); if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_ENABLE, &enable); if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_motor_position, &position); if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_realtime_speed, &velocity); if (ret != MOTOR_OK) return ret;
    next.valid_fields = MOTOR_STATUS_VALID_ALARM | MOTOR_STATUS_VALID_POSITION |
                        MOTOR_STATUS_VALID_VELOCITY;
    next.alarm_code = alarm;
    next.position = position;
    next.velocity = velocity;
    /* 使能状态来自设备寄存器，不使用基类中的命令影子状态冒充反馈。 */
    if (enable != 0U) next.state_flags |= MOTOR_STATE_ENABLED;
    if ((state & (1U << 3)) != 0U) {
        next.state_flags |= MOTOR_STATE_RUNNING | MOTOR_STATE_BUSY;
    } else {
        /* 手册没有单独的“到位”位；非 busy 只能表示当前未执行运动。 */
        next.state_flags |= MOTOR_STATE_TARGET_REACHED;
    }
    if (alarm != 0U || (state & (1U << 2)) != 0U) {
        next.state_flags |= MOTOR_STATE_FAULT;
    }

    /* 整个状态快照读取成功后，才同步位置和速度缓存及其有效位。 */
    self->cached_position = position;
    self->cached_velocity = velocity;
    self->cache_valid_fields |= MOTOR_CACHE_VALID_POSITION | MOTOR_CACHE_VALID_VELOCITY;
    *status = next;
    return MOTOR_OK;
}

/* 相对运动直接使用 PMC006B6 原生位置计数，不在底层换算为毫米。 */
static int stepper_move_relative(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t magnitude;
    uint16_t direction;
    int ret = stepper_check_relative(position, &magnitude, &direction);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_check_ready(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_DIRECTION, direction);
    if (ret == MOTOR_OK) {
        /* 写入无符号绝对值后，设备按方向寄存器执行相对运动。 */
        ret = stepper_write_u32(self, &s_pmc_relative_position, magnitude);
    }
    return ret;
}
/* 绝对运动目标值使用 PMC006B6 控制器原生位置单位。 */
static int stepper_move_absolute(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value; int ret = stepper_check_i32(position, &value);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_check_ready(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_absolute_position, value);
    return ret;
}
static int stepper_set_velocity(struct motor_base *me, int32_t velocity)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret = stepper_check_ready(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_velocity, velocity);
    if (ret == MOTOR_OK) {
        self->cached_velocity = velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return ret;
}
static int stepper_get_velocity(struct motor_base *me, int32_t *velocity)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret = stepper_read_s32(self, &s_pmc_realtime_speed, velocity);
    if (ret == MOTOR_OK) {
        self->cached_velocity = *velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return ret;
}
static int stepper_set_acceleration(struct motor_base *me, uint32_t acceleration)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;
    if (acceleration > 0xffffU) return MOTOR_ERR_RANGE;
    ret = stepper_check_ready(self);
    if (ret == MOTOR_OK) {
        ret = stepper_write(self, PMC_REG_ACCELERATION, (uint16_t)acceleration);
    }
    return ret;
}
static int stepper_set_deceleration(struct motor_base *me, uint32_t deceleration)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;
    if (deceleration > 0xffffU) return MOTOR_ERR_RANGE;
    ret = stepper_check_ready(self);
    if (ret == MOTOR_OK) {
        ret = stepper_write(self, PMC_REG_DECELERATION, (uint16_t)deceleration);
    }
    return ret;
}
static int stepper_get_position(struct motor_base *me, int64_t *position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    int ret = stepper_read_s32(self, &s_pmc_motor_position, &value);
    if (ret == MOTOR_OK) {
        *position = value;
        self->cached_position = value;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_POSITION;
    }
    return ret;
}
static int stepper_get_encoder_position(struct motor_base *me, int64_t *position)
{
    int32_t value; int ret = stepper_read_s32(container_of(me, struct motor_stepper, base), &s_pmc_encoder_position, &value);
    if (ret == MOTOR_OK) *position = value;
    return ret;
}
static int stepper_set_mode(struct motor_base *me, uint32_t mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;
    if (!stepper_mode_is_valid(mode)) return MOTOR_ERR_RANGE;
    ret = stepper_check_ready(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_MODE, (uint16_t)mode);
    if (ret == MOTOR_OK) {
        self->cached_mode = mode;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE;
    }
    return ret;
}
static int stepper_get_mode(struct motor_base *me, uint32_t *mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint16_t raw; int ret = stepper_read(self, PMC_REG_MODE, &raw);
    if (ret == MOTOR_OK) {
        self->cached_mode = raw;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE;
        *mode = raw;
    }
    return ret;
}
static int stepper_save(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base), PMC_REG_SAVE, 2U);
}
static int stepper_read_parameter(struct motor_base *me, uint16_t address, uint32_t *value)
{
    uint16_t raw; int ret = stepper_read(container_of(me, struct motor_stepper, base), address, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return ret;
}
static int stepper_write_parameter(struct motor_base *me, uint16_t address, uint32_t value)
{
    if (value > 0xffffU) return MOTOR_ERR_RANGE;
    return stepper_write(container_of(me, struct motor_stepper, base), address, (uint16_t)value);
}

static const struct motor_ops stepper_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE |
                       MOTOR_CAP_STOP | MOTOR_CAP_CLEAR_FAULT,
    .init = stepper_init_op, .deinit = NULL, .enable = stepper_enable,
    .disable = stepper_disable, .stop = stepper_stop, .quick_stop = NULL,
    .reset = NULL, .clear_fault = stepper_clear_fault,
};
static const struct motor_motion_ops stepper_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_SET_VELOCITY | MOTOR_CAP_SET_ACCELERATION |
                       MOTOR_CAP_SET_DECELERATION,
    .move_relative = stepper_move_relative, .move_absolute = stepper_move_absolute,
    .set_velocity = stepper_set_velocity,
    .set_acceleration = stepper_set_acceleration, .set_deceleration = stepper_set_deceleration,
    .home = NULL,
};
static const struct motor_feedback_ops stepper_feedback_ops = {
    .capability_mask = MOTOR_CAP_GET_POSITION | MOTOR_CAP_GET_ENCODER_POSITION |
                       MOTOR_CAP_GET_VELOCITY | MOTOR_CAP_GET_ALARM |
                       MOTOR_CAP_GET_STATUS,
    .get_position = stepper_get_position, .get_encoder_position = stepper_get_encoder_position,
    .get_velocity = stepper_get_velocity, .get_current = NULL, .get_temperature = NULL,
    .get_alarm = stepper_get_alarm, .get_status = stepper_status,
};
static const struct motor_config_ops stepper_config_ops = {
    .capability_mask = MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE |
                       MOTOR_CAP_SAVE_PARAMETERS | MOTOR_CAP_READ_PARAMETER |
                       MOTOR_CAP_WRITE_PARAMETER,
    .set_mode = stepper_set_mode, .get_mode = stepper_get_mode, .save_parameters = stepper_save,
    .read_parameter = stepper_read_parameter, .write_parameter = stepper_write_parameter,
};

/* 组装对象、能力位和四组 ops；不在构造阶段发布全局句柄。 */
int motor_stepper_init(struct motor_stepper *motor, const char *name,
                       const struct motor_modbus_endpoint *endpoint)
{
    if (motor == NULL || name == NULL || endpoint == NULL || endpoint->bus == NULL) return MOTOR_ERR_INVALID;
    motor->endpoint = *endpoint;
    motor->cache_valid_fields = 0U;
    return motor_base_init(&motor->base, name, &stepper_ops,
                           &stepper_motion_ops, &stepper_feedback_ops, &stepper_config_ops);
}

