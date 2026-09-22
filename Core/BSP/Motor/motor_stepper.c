/**
 * @file    motor_stepper.c
 * @brief   PMC006B6 步进电机的原生运动与反馈实现。
 *
 * 位置使用控制器原生位置计数，速度使用手册定义的 pps 等原生单位。
 * 所有通信均通过 modbus_bus 完成，驱动层不直接操作 UART 或 CRC。
 */
#include "motor_stepper.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "common.h"
#include "modbus_bus.h"

/* PMC006B6 的地址使用手册中的对象字典地址。 */
#define PMC_REG_ERROR              ((uint16_t)0x6000U)
#define PMC_REG_STATE              ((uint16_t)0x6001U)
#define PMC_REG_DIRECTION          ((uint16_t)0x6002U)
#define PMC_REG_VELOCITY           ((uint16_t)0x6003U)
#define PMC_REG_RELATIVE_POSITION  ((uint16_t)0x6005U)
#define PMC_REG_MODE               ((uint16_t)0x6007U)
#define PMC_REG_START_SPEED        ((uint16_t)0x6008U)
#define PMC_REG_STOP_SPEED         ((uint16_t)0x6009U)
#define PMC_REG_ACCELERATION       ((uint16_t)0x600AU)
#define PMC_REG_DECELERATION       ((uint16_t)0x600BU)
#define PMC_REG_MOTOR_POSITION     ((uint16_t)0x600EU)
#define PMC_REG_ENABLE              ((uint16_t)0x6011U)
#define PMC_REG_ABSOLUTE_POSITION  ((uint16_t)0x6044U)
#define PMC_REG_HALT               ((uint16_t)0x6053U)
#define PMC_REG_ENCODER_POSITION   ((uint16_t)0x6089U)
#define PMC_REG_REALTIME_SPEED     ((uint16_t)0x607FU)
#define PMC_REG_PROFILE_ACCEL      ((uint16_t)0x6067U)
#define PMC_REG_PROFILE_DECEL      ((uint16_t)0x6069U)
#define PMC_REG_PROFILE_START      ((uint16_t)0x606BU)
#define PMC_REG_PROFILE_STOP       ((uint16_t)0x606DU)
#define PMC_REG_PROFILE_VELOCITY   ((uint16_t)0x6072U)
#define PMC_REG_PROFILE_POSITION   ((uint16_t)0x6074U)
#define PMC_REG_PROFILE_CONTROL    ((uint16_t)0x6070U)
#define PMC_REG_PROFILE_STATUS     ((uint16_t)0x6071U)
#define PMC_REG_SAVE               ((uint16_t)0x200FU)

#define PMC_STATE_BIT_STALL        (UINT16_C(1) << 2)
#define PMC_STATE_BIT_BUSY         (UINT16_C(1) << 3)
#define PMC_PROFILE_BIT_REACHED    (UINT16_C(1) << 10)

#define PMC_MODE_BIT(mode)         (UINT32_C(1) << (mode))
#define PMC_MODE_MASK_POSITION     PMC_MODE_BIT(MOTOR_STEPPER_MODE_POSITION)
#define PMC_MODE_MASK_SPEED        PMC_MODE_BIT(MOTOR_STEPPER_MODE_SPEED)
#define PMC_MODE_MASK_PROFILE      (PMC_MODE_BIT(MOTOR_STEPPER_MODE_PP) | \
                                    PMC_MODE_BIT(MOTOR_STEPPER_MODE_PV))
#define PMC_MODE_MASK_ALL          (PMC_MODE_MASK_POSITION | PMC_MODE_MASK_SPEED | \
                                    PMC_MODE_MASK_PROFILE)

static const struct motor_register32 s_pmc_velocity = {
    PMC_REG_VELOCITY, PMC_REG_VELOCITY + 1U
};
static const struct motor_register32 s_pmc_relative_position = {
    PMC_REG_RELATIVE_POSITION, PMC_REG_RELATIVE_POSITION + 1U
};
static const struct motor_register32 s_pmc_absolute_position = {
    PMC_REG_ABSOLUTE_POSITION, PMC_REG_ABSOLUTE_POSITION + 1U
};
static const struct motor_register32 s_pmc_motor_position = {
    PMC_REG_MOTOR_POSITION, PMC_REG_MOTOR_POSITION + 1U
};
static const struct motor_register32 s_pmc_encoder_position = {
    PMC_REG_ENCODER_POSITION, PMC_REG_ENCODER_POSITION + 1U
};
static const struct motor_register32 s_pmc_realtime_speed = {
    PMC_REG_REALTIME_SPEED, PMC_REG_REALTIME_SPEED + 1U
};
static const struct motor_register32 s_pmc_profile_acceleration = {
    PMC_REG_PROFILE_ACCEL, PMC_REG_PROFILE_ACCEL + 1U
};
static const struct motor_register32 s_pmc_profile_deceleration = {
    PMC_REG_PROFILE_DECEL, PMC_REG_PROFILE_DECEL + 1U
};
static const struct motor_register32 s_pmc_profile_velocity = {
    PMC_REG_PROFILE_VELOCITY, PMC_REG_PROFILE_VELOCITY + 1U
};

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
    return stepper_map_bus_error(modbus_bus_write_register(
        self->endpoint.bus, self->endpoint.slave_id, reg, value));
}

static int stepper_read(struct motor_stepper *self, uint16_t reg, uint16_t *value)
{
    return stepper_map_bus_error(modbus_bus_read_holding(
        self->endpoint.bus, self->endpoint.slave_id, reg, value, 1U));
}

/* PMC006B6 的 32 位量按显式高低字地址写入，避免依赖内存字节序。 */
static int stepper_write_s32(struct motor_stepper *self,
                             const struct motor_register32 *map,
                             int32_t value)
{
    uint16_t words[2];
    motor_modbus_s32_to_words(value, &words[0], &words[1]);
    return stepper_map_bus_error(modbus_bus_write_registers(
        self->endpoint.bus, self->endpoint.slave_id, map->high_reg, words, 2U));
}

static int stepper_write_u32(struct motor_stepper *self,
                             const struct motor_register32 *map,
                             uint32_t value)
{
    uint16_t words[2];
    motor_modbus_u32_to_words(value, &words[0], &words[1]);
    return stepper_map_bus_error(modbus_bus_write_registers(
        self->endpoint.bus, self->endpoint.slave_id, map->high_reg, words, 2U));
}

static int stepper_read_s32(struct motor_stepper *self,
                            const struct motor_register32 *map,
                            int32_t *value)
{
    uint16_t words[2];
    int ret = stepper_map_bus_error(modbus_bus_read_holding(
        self->endpoint.bus, self->endpoint.slave_id, map->high_reg, words, 2U));
    if (ret == MOTOR_OK) {
        *value = motor_modbus_s32_from_words(words[0], words[1]);
    }
    return ret;
}

/*
 * 参数策略表：每个模式和参数组合都明确声明 busy 时的行为。
 * 不能用一个通用“设备空闲”检查覆盖位置、速度和 PP/PV 参数。
 */
enum stepper_parameter_id {
    STEPPER_PARAMETER_RELATIVE_POSITION,
    STEPPER_PARAMETER_ABSOLUTE_POSITION,
    STEPPER_PARAMETER_VELOCITY,
    STEPPER_PARAMETER_ACCELERATION,
    STEPPER_PARAMETER_DECELERATION,
    STEPPER_PARAMETER_MODE
};

enum motor_stepper_busy_policy {
    MOTOR_STEPPER_REQUIRE_IDLE,
    MOTOR_STEPPER_ALLOW_BUSY,
    MOTOR_STEPPER_ALLOW_BUSY_PROFILE
};

struct stepper_parameter_policy {
    enum stepper_parameter_id parameter;
    uint32_t mode_mask;
    enum motor_stepper_busy_policy busy_policy;
};

static const struct stepper_parameter_policy s_stepper_policies[] = {
    { STEPPER_PARAMETER_RELATIVE_POSITION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_ABSOLUTE_POSITION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_VELOCITY, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_VELOCITY, PMC_MODE_MASK_SPEED,
      MOTOR_STEPPER_ALLOW_BUSY },
    { STEPPER_PARAMETER_VELOCITY, PMC_MODE_MASK_PROFILE,
      MOTOR_STEPPER_ALLOW_BUSY_PROFILE },
    { STEPPER_PARAMETER_ACCELERATION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_ACCELERATION, PMC_MODE_MASK_SPEED,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_ACCELERATION, PMC_MODE_MASK_PROFILE,
      MOTOR_STEPPER_ALLOW_BUSY_PROFILE },
    { STEPPER_PARAMETER_DECELERATION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_DECELERATION, PMC_MODE_MASK_SPEED,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_DECELERATION, PMC_MODE_MASK_PROFILE,
      MOTOR_STEPPER_ALLOW_BUSY_PROFILE },
    { STEPPER_PARAMETER_MODE, PMC_MODE_MASK_ALL,
      MOTOR_STEPPER_REQUIRE_IDLE }
};

static int stepper_mode_is_valid(uint32_t mode)
{
    return mode == MOTOR_STEPPER_MODE_POSITION ||
           mode == MOTOR_STEPPER_MODE_SPEED ||
           mode == MOTOR_STEPPER_MODE_PP ||
           mode == MOTOR_STEPPER_MODE_PV;
}

/* 读取当前工作模式；缓存只用于减少重复读，不把初始零值当作有效模式。 */
static int stepper_get_current_mode(struct motor_stepper *self, uint32_t *mode)
{
    uint16_t raw;
    int ret;

    if (mode == NULL) return MOTOR_ERR_INVALID;
    if ((self->cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U) {
        *mode = self->cached_mode;
        return MOTOR_OK;
    }

    ret = stepper_read(self, PMC_REG_MODE, &raw);
    if (ret == MOTOR_OK) {
        self->cached_mode = raw;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE;
        *mode = raw;
    }
    return ret;
}

static const struct stepper_parameter_policy *stepper_find_policy(
    enum stepper_parameter_id parameter, uint32_t mode)
{
    size_t i;
    uint32_t mode_bit;

    if (!stepper_mode_is_valid(mode) || mode >= 32U) return NULL;
    mode_bit = PMC_MODE_BIT(mode);
    for (i = 0U; i < sizeof(s_stepper_policies) / sizeof(s_stepper_policies[0]); ++i) {
        if (s_stepper_policies[i].parameter == parameter &&
            (s_stepper_policies[i].mode_mask & mode_bit) != 0U) {
            return &s_stepper_policies[i];
        }
    }
    return NULL;
}

static int stepper_require_idle(struct motor_stepper *self);

static int stepper_apply_policy(struct motor_stepper *self,
                                enum stepper_parameter_id parameter,
                                uint32_t mode)
{
    const struct stepper_parameter_policy *policy =
        stepper_find_policy(parameter, mode);
    if (policy == NULL) return MOTOR_ERR_INVALID;
    if (policy->busy_policy != MOTOR_STEPPER_REQUIRE_IDLE) return MOTOR_OK;

    return stepper_require_idle(self);
}

static int stepper_require_idle(struct motor_stepper *self)
{
    uint16_t state = 0U;
    int ret = stepper_read(self, PMC_REG_STATE, &state);
    if (ret != MOTOR_OK) return ret;
    return (state & PMC_STATE_BIT_BUSY) != 0U ? MOTOR_ERR_BUSY : MOTOR_OK;
}

static int stepper_check_i32(int64_t value, int32_t *out)
{
    if (out == NULL || value < INT32_MIN || value > INT32_MAX) {
        return MOTOR_ERR_RANGE;
    }
    *out = (int32_t)value;
    return MOTOR_OK;
}

/* 相对位移是无符号 32 位，方向由 0x6002 单独指定，0 位移按手册拒绝。 */
static int stepper_check_relative(int64_t position,
                                  uint32_t *magnitude,
                                  uint16_t *direction)
{
    uint64_t absolute_value;

    if (magnitude == NULL || direction == NULL || position == 0) {
        return MOTOR_ERR_RANGE;
    }
    if (position > 0) {
        absolute_value = (uint64_t)position;
        *direction = 1U;
    } else {
        /* 安全处理 INT64_MIN，避免直接取负溢出。 */
        absolute_value = (uint64_t)(-(position + 1)) + 1ULL;
        *direction = 0U;
    }
    if (absolute_value > UINT32_MAX) return MOTOR_ERR_RANGE;
    *magnitude = (uint32_t)absolute_value;
    return MOTOR_OK;
}

/* 普通位置模式的档位只有 0..8；速度模式允许手册规定的完整 16 位范围。 */
static int stepper_check_basic_u16(uint32_t mode, uint32_t value)
{
    if (value > UINT16_MAX) return MOTOR_ERR_RANGE;
    if (mode == MOTOR_STEPPER_MODE_POSITION && value > 8U) {
        return MOTOR_ERR_RANGE;
    }
    return MOTOR_OK;
}

/* ops 回调只检查共享总线；公共状态由 motor_base 包装函数维护。 */
static int stepper_init_op(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return modbus_bus_is_initialized(self->endpoint.bus) ?
           MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}

static int stepper_enable(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base),
                         PMC_REG_ENABLE, 1U);
}

static int stepper_disable(struct motor_base *me)
{
    return stepper_write(container_of(me, struct motor_stepper, base),
                         PMC_REG_ENABLE, 0U);
}

static int stepper_stop(struct motor_base *me)
{
    /* 0x6053 是手册定义的终止运动寄存器，不等同于快速停止。 */
    return stepper_write(container_of(me, struct motor_stepper, base),
                         PMC_REG_HALT, 1U);
}

static int stepper_clear_fault(struct motor_base *me)
{
    /* 向 0x6000 写 0xFF 清除全部错误位，写 0 没有清除语义。 */
    return stepper_write(container_of(me, struct motor_stepper, base),
                         PMC_REG_ERROR, 0xFFU);
}

static int stepper_get_alarm(struct motor_base *me, uint32_t *alarm)
{
    uint16_t raw;
    int ret = stepper_read(container_of(me, struct motor_stepper, base),
                           PMC_REG_ERROR, &raw);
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
    uint16_t profile_status = 0U;
    uint16_t raw_mode = 0U;
    uint32_t mode;
    int32_t position = 0;
    int32_t velocity = 0;
    int ret;

    if (status == NULL) return MOTOR_ERR_INVALID;
    memset(&next, 0, sizeof(next));

    ret = stepper_read(self, PMC_REG_ERROR, &alarm);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_STATE, &state);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_ENABLE, &enable);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_motor_position, &position);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_MODE, &raw_mode);
    if (ret != MOTOR_OK) return ret;
    mode = raw_mode;

    /* 开环设备不能读取闭环专属实时速度寄存器。 */
    if (self->config.hardware_type != MOTOR_STEPPER_OPEN_LOOP) {
        ret = stepper_read_s32(self, &s_pmc_realtime_speed, &velocity);
        if (ret != MOTOR_OK) return ret;
    }

    /* 只有 PP 模式有手册明确的目标到达位。 */
    if (mode == MOTOR_STEPPER_MODE_PP) {
        ret = stepper_read(self, PMC_REG_PROFILE_STATUS, &profile_status);
        if (ret != MOTOR_OK) return ret;
    }

    next.valid_fields = MOTOR_STATUS_VALID_ALARM | MOTOR_STATUS_VALID_POSITION;
    next.alarm_code = alarm;
    next.position = position;
    if (self->config.hardware_type != MOTOR_STEPPER_OPEN_LOOP) {
        next.valid_fields |= MOTOR_STATUS_VALID_VELOCITY;
        next.velocity = velocity;
    }

    if (enable != 0U) next.state_flags |= MOTOR_STATE_ENABLED;
    if ((state & PMC_STATE_BIT_BUSY) != 0U) {
        next.state_flags |= MOTOR_STATE_RUNNING | MOTOR_STATE_BUSY;
    }
    if (mode == MOTOR_STEPPER_MODE_PP &&
        (profile_status & PMC_PROFILE_BIT_REACHED) != 0U) {
        next.state_flags |= MOTOR_STATE_TARGET_REACHED;
    }
    if (alarm != 0U || (state & PMC_STATE_BIT_STALL) != 0U) {
        next.state_flags |= MOTOR_STATE_FAULT;
    }

    /* 全部读取成功后再更新缓存，失败时保留旧缓存和旧有效位。 */
    self->cached_controller_state = state;
    self->cached_alarm_status = alarm;
    self->cached_enable_value = enable;
    self->controller_cache_valid_fields =
        MOTOR_STEPPER_CACHE_VALID_CONTROLLER_STATE |
        MOTOR_STEPPER_CACHE_VALID_ALARM_STATUS |
        MOTOR_STEPPER_CACHE_VALID_ENABLE_VALUE;
    if (mode == MOTOR_STEPPER_MODE_PP) {
        self->cached_profile_status = profile_status;
        self->controller_cache_valid_fields |= MOTOR_STEPPER_CACHE_VALID_PROFILE_STATUS;
    }
    self->cached_mode = mode;
    self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE | MOTOR_CACHE_VALID_POSITION;
    self->cached_position = position;
    if (self->config.hardware_type != MOTOR_STEPPER_OPEN_LOOP) {
        self->cached_velocity = velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    *status = next;
    return MOTOR_OK;
}

/* 相对运动只对应基础位置模式；PP/PV 目标由专属 profile 扩展接口设置。 */
static int stepper_move_relative(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t magnitude;
    uint16_t direction;
    uint32_t mode;
    int ret = stepper_check_relative(position, &magnitude, &direction);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_get_current_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_RELATIVE_POSITION, mode);
    }
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_DIRECTION, direction);
    if (ret == MOTOR_OK) ret = stepper_write_u32(self, &s_pmc_relative_position, magnitude);
    return ret;
}

/* 绝对位置为 0 是手册定义的错误输入，必须在任何总线访问前拒绝。 */
static int stepper_move_absolute(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    uint32_t mode;
    int ret;

    if (position == 0) return MOTOR_ERR_RANGE;
    ret = stepper_check_i32(position, &value);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_get_current_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_ABSOLUTE_POSITION, mode);
    }
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_absolute_position, value);
    return ret;
}

static int stepper_set_velocity(struct motor_base *me, int32_t velocity)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    const struct motor_register32 *map = &s_pmc_velocity;
    uint32_t mode;
    int ret = stepper_get_current_mode(self, &mode);

    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_VELOCITY, mode);
    }
    if (ret == MOTOR_OK && (mode == MOTOR_STEPPER_MODE_PP ||
                            mode == MOTOR_STEPPER_MODE_PV)) {
        map = &s_pmc_profile_velocity;
    }
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, map, velocity);
    if (ret == MOTOR_OK) {
        self->cached_velocity = velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return ret;
}

static int stepper_get_velocity(struct motor_base *me, int32_t *velocity)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;

    if (self->config.hardware_type == MOTOR_STEPPER_OPEN_LOOP) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    ret = stepper_read_s32(self, &s_pmc_realtime_speed, velocity);
    if (ret == MOTOR_OK) {
        self->cached_velocity = *velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return ret;
}

static int stepper_set_acceleration(struct motor_base *me, uint32_t acceleration)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t mode;
    int ret = stepper_get_current_mode(self, &mode);

    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_ACCELERATION, mode);
    }
    if (ret != MOTOR_OK) return ret;

    if (mode == MOTOR_STEPPER_MODE_PP || mode == MOTOR_STEPPER_MODE_PV) {
        return stepper_write_u32(self, &s_pmc_profile_acceleration, acceleration);
    }
    ret = stepper_check_basic_u16(mode, acceleration);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_ACCELERATION,
                                              (uint16_t)acceleration);
    return ret;
}

static int stepper_set_deceleration(struct motor_base *me, uint32_t deceleration)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t mode;
    int ret = stepper_get_current_mode(self, &mode);

    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_DECELERATION, mode);
    }
    if (ret != MOTOR_OK) return ret;

    if (mode == MOTOR_STEPPER_MODE_PP || mode == MOTOR_STEPPER_MODE_PV) {
        return stepper_write_u32(self, &s_pmc_profile_deceleration, deceleration);
    }
    ret = stepper_check_basic_u16(mode, deceleration);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_DECELERATION,
                                              (uint16_t)deceleration);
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
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    int ret;

    if (self->config.hardware_type == MOTOR_STEPPER_OPEN_LOOP) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    ret = stepper_read_s32(self, &s_pmc_encoder_position, &value);
    if (ret == MOTOR_OK) *position = value;
    return ret;
}

static int stepper_set_mode(struct motor_base *me, uint32_t mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;

    if (!stepper_mode_is_valid(mode)) return MOTOR_ERR_RANGE;
    ret = stepper_apply_policy(self, STEPPER_PARAMETER_MODE, mode);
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
    return stepper_get_current_mode(self, mode);
}

static int stepper_save(struct motor_base *me)
{
    /* 0x200F 表格标为只读，但手册正文明确 2 表示保存对象字典。 */
    return stepper_write(container_of(me, struct motor_stepper, base),
                         PMC_REG_SAVE, 2U);
}

static int stepper_read_parameter(struct motor_base *me,
                                  uint16_t address,
                                  uint32_t *value)
{
    uint16_t raw;
    int ret = stepper_read(container_of(me, struct motor_stepper, base),
                           address, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return ret;
}

static int stepper_write_parameter(struct motor_base *me,
                                   uint16_t address,
                                   uint32_t value)
{
    if (value > UINT16_MAX) return MOTOR_ERR_RANGE;
    return stepper_write(container_of(me, struct motor_stepper, base),
                         address, (uint16_t)value);
}

static const struct motor_ops stepper_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE |
                       MOTOR_CAP_STOP | MOTOR_CAP_CLEAR_FAULT,
    .init = stepper_init_op,
    .deinit = NULL,
    .enable = stepper_enable,
    .disable = stepper_disable,
    .stop = stepper_stop,
    .quick_stop = NULL,
    .reset = NULL,
    .clear_fault = stepper_clear_fault
};

static const struct motor_motion_ops stepper_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_SET_VELOCITY | MOTOR_CAP_SET_ACCELERATION |
                       MOTOR_CAP_SET_DECELERATION,
    .move_relative = stepper_move_relative,
    .move_absolute = stepper_move_absolute,
    .set_velocity = stepper_set_velocity,
    .set_acceleration = stepper_set_acceleration,
    .set_deceleration = stepper_set_deceleration,
    .home = NULL
};

static const struct motor_feedback_ops stepper_feedback_open_loop_ops = {
    .capability_mask = MOTOR_CAP_GET_POSITION | MOTOR_CAP_GET_ALARM |
                       MOTOR_CAP_GET_STATUS,
    .get_position = stepper_get_position,
    .get_encoder_position = NULL,
    .get_velocity = NULL,
    .get_current = NULL,
    .get_temperature = NULL,
    .get_alarm = stepper_get_alarm,
    .get_status = stepper_status
};

static const struct motor_feedback_ops stepper_feedback_closed_loop_ops = {
    .capability_mask = MOTOR_CAP_GET_POSITION | MOTOR_CAP_GET_ENCODER_POSITION |
                       MOTOR_CAP_GET_VELOCITY | MOTOR_CAP_GET_ALARM |
                       MOTOR_CAP_GET_STATUS,
    .get_position = stepper_get_position,
    .get_encoder_position = stepper_get_encoder_position,
    .get_velocity = stepper_get_velocity,
    .get_current = NULL,
    .get_temperature = NULL,
    .get_alarm = stepper_get_alarm,
    .get_status = stepper_status
};

static const struct motor_config_ops stepper_config_ops = {
    .capability_mask = MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE |
                       MOTOR_CAP_SAVE_PARAMETERS | MOTOR_CAP_READ_PARAMETER |
                       MOTOR_CAP_WRITE_PARAMETER,
    .set_mode = stepper_set_mode,
    .get_mode = stepper_get_mode,
    .save_parameters = stepper_save,
    .read_parameter = stepper_read_parameter,
    .write_parameter = stepper_write_parameter
};

/* 组装对象、硬件 profile、能力位和四组 ops；不在构造阶段发布全局句柄。 */
int motor_stepper_init(struct motor_stepper *motor,
                       const char *name,
                       const struct motor_modbus_endpoint *endpoint,
                       const struct motor_stepper_config *config)
{
    const struct motor_feedback_ops *feedback_ops;

    if (motor == NULL || name == NULL || endpoint == NULL ||
        endpoint->bus == NULL || config == NULL) {
        return MOTOR_ERR_INVALID;
    }
    if (config->hardware_type != MOTOR_STEPPER_OPEN_LOOP &&
        config->hardware_type != MOTOR_STEPPER_INCREMENTAL_CLOSED_LOOP &&
        config->hardware_type != MOTOR_STEPPER_ABSOLUTE_CLOSED_LOOP) {
        return MOTOR_ERR_INVALID;
    }
    if ((config->feature_mask & ~MOTOR_STEPPER_FEATURE_ALL) != 0U) {
        return MOTOR_ERR_INVALID;
    }
    if (config->hardware_type == MOTOR_STEPPER_OPEN_LOOP &&
        (config->feature_mask & MOTOR_STEPPER_FEATURE_CLOSED_LOOP) != 0U) {
        return MOTOR_ERR_INVALID;
    }

    feedback_ops = config->hardware_type == MOTOR_STEPPER_OPEN_LOOP ?
                   &stepper_feedback_open_loop_ops :
                   &stepper_feedback_closed_loop_ops;

    motor->endpoint = *endpoint;
    motor->config = *config;
    motor->cached_velocity = 0;
    motor->cached_position = 0;
    motor->cached_mode = 0;
    motor->cache_valid_fields = 0U;
    motor->cached_controller_state = 0U;
    motor->cached_alarm_status = 0U;
    motor->cached_profile_status = 0U;
    motor->cached_enable_value = 0U;
    motor->controller_cache_valid_fields = 0U;

    return motor_base_init(&motor->base, name, &stepper_ops,
                           &stepper_motion_ops, feedback_ops,
                           &stepper_config_ops);
}
