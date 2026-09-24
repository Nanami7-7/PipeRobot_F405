/**
 * @file    motor_era.c
 * @brief   时代电机 YZ-AIM 的原生运动、反馈和专用功能实现。
 *
 * 标准寄存器访问通过 modbus_bus 完成；0x78 和 0x7B 等设备专用功能码
 * 通过原始 RTU 事务发送，避免把设备语义泄漏到通用总线层。
 */
#include "motor_era.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "common.h"
#include "modbus_bus.h"
#include "motor_modbus.h"
#include "motor_era_protocol.h"
/* 驱动内部专用功能的前置声明，不向公共头文件暴露。 */
#if defined(__GNUC__)
#define MOTOR_ERA_UNUSED __attribute__((unused))
#else
#define MOTOR_ERA_UNUSED
#endif
static int motor_era_set_special_function(struct motor_era *motor,
                                          uint32_t function);
static MOTOR_ERA_UNUSED int motor_era_set_multiturn_zero(struct motor_era *motor);

/* YZ-AIM 手册中的保持寄存器和设备专用功能码。 */
#define ERA_REG_ENABLE          ((uint16_t)0x01U)
#define ERA_REG_TARGET_SPEED    ((uint16_t)0x02U)
#define ERA_REG_ACCELERATION    ((uint16_t)0x03U)
#define ERA_REG_ALARM           ((uint16_t)0x0eU)
#define ERA_REG_CURRENT         ((uint16_t)0x0fU)
#define ERA_REG_REAL_SPEED      ((uint16_t)0x10U)
#define ERA_REG_TEMPERATURE     ((uint16_t)0x12U)
#define ERA_REG_SAVE            ((uint16_t)0x14U)
#define ERA_REG_POSITION_LOW    ((uint16_t)0x16U)
#define ERA_REG_SPECIAL         ((uint16_t)0x19U)
#define ERA_REG_GEAR_NUMERATOR  ((uint16_t)0x0aU)

/* 时代电机驱动只接收统一的总线结果，不直接处理 UART 或 libmodbus errno。 */
static int era_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_OK) return MOTOR_OK;
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_BUSY) return MOTOR_ERR_BUSY;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    if (ret == MODBUS_BUS_ERR_PROTOCOL) return MOTOR_ERR_PROTOCOL;
    if (ret == MODBUS_BUS_ERR_DEVICE) return MOTOR_ERR_DEVICE;
    return MOTOR_ERR_IO;
}
static int era_write(struct motor_era *self, uint16_t reg, uint16_t value)
{
    return era_map_bus_error(modbus_bus_write_register(self->endpoint.bus, self->endpoint.slave_id, reg, value));
}
static int era_read(struct motor_era *self, uint16_t reg, uint16_t *value)
{
    return era_map_bus_error(modbus_bus_read_holding(self->endpoint.bus, self->endpoint.slave_id, reg, value, 1U));
}
/* 0x10 的当前速度是有符号原始值，不能先按无符号数参与除法。 */
static int era_read_s16(struct motor_era *self, uint16_t reg, int16_t *value)
{
    uint16_t raw;
    int ret;

    ret = era_read(self, reg, &raw);
    if (ret == MOTOR_OK) *value = (int16_t)raw;
    return ret;
}
/* YZ-AIM 的位置字序为低字在前，读取后再按手册顺序组合成有符号 32 位值。 */
static int era_read_position(struct motor_era *self, int32_t *position)
{
    uint16_t words[2];
    int ret = era_map_bus_error(modbus_bus_read_holding(self->endpoint.bus, self->endpoint.slave_id,
                                                         ERA_REG_POSITION_LOW, words, 2U));
    if (ret == MOTOR_OK) {
        /* 手册明确规定 0x16 为低 16 位、0x17 为高 16 位。 */
        *position = motor_modbus_s32_from_words(words[1], words[0]);
    }
    return ret;
}

/* 公共初始化回调只确认总线可用，不提前修改使能或运行状态。 */
static int era_init_op(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    return modbus_bus_is_initialized(self->endpoint.bus) ? MOTOR_OK : MOTOR_ERR_NOT_INITIALIZED;
}
static int era_enable(struct motor_base *me)
{
    return era_write(container_of(me, struct motor_era, base), ERA_REG_ENABLE, 1U);
}
static int era_disable(struct motor_base *me)
{
    return era_write(container_of(me, struct motor_era, base), ERA_REG_ENABLE, 0U);
}

/* 只有目标速度寄存器写入成功，才更新目标速度影子缓存。 */
static int era_write_target_velocity(struct motor_era *self, int32_t velocity)
{
    int ret = era_write(self, ERA_REG_TARGET_SPEED, (uint16_t)velocity);

    if (ret == MOTOR_OK) {
        self->cached_target_velocity = velocity;
        self->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_TARGET_VELOCITY;
    }
    return ret;
}

/*
 * 时代电机没有已确认的独立软件停止寄存器。本项目将写目标速度 0
 * 作为轴 3 的尽力而为普通停止语义；它不是硬件急停，也不等价于
 * motor_quick_stop()。只有写寄存器成功后，公共层才会清除运动请求状态。
 */
static int era_stop(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);

    return era_write_target_velocity(self, 0);
}
static int era_status(struct motor_base *me, struct motor_status *status)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    struct motor_status next;
    uint16_t enable, alarm, current, temperature;
    int16_t velocity_raw;
    int32_t position;
    int ret;

    memset(&next, 0, sizeof(next));
    ret = era_read(self, ERA_REG_ENABLE, &enable); if (ret != MOTOR_OK) return ret;
    ret = era_read(self, ERA_REG_ALARM, &alarm); if (ret != MOTOR_OK) return ret;
    ret = era_read(self, ERA_REG_CURRENT, &current); if (ret != MOTOR_OK) return ret;
    ret = era_read_s16(self, ERA_REG_REAL_SPEED, &velocity_raw); if (ret != MOTOR_OK) return ret;
    ret = era_read(self, ERA_REG_TEMPERATURE, &temperature); if (ret != MOTOR_OK) return ret;
    ret = era_read_position(self, &position); if (ret != MOTOR_OK) return ret;

    next.valid_fields = MOTOR_STATUS_VALID_ALARM | MOTOR_STATUS_VALID_CURRENT |
                        MOTOR_STATUS_VALID_VELOCITY | MOTOR_STATUS_VALID_TEMPERATURE |
                        MOTOR_STATUS_VALID_POSITION;
    next.alarm_code = alarm;
    next.current = current; /* 电流保留手册原生值，原始值除以 2000 才是安培。 */
    next.velocity = (int32_t)velocity_raw / 10;
    next.temperature = temperature;
    next.position = position;

    /* 使能状态直接读取设备寄存器，不使用最近一次命令的影子状态冒充反馈。 */
    if ((enable & 1U) != 0U) next.state_flags |= MOTOR_STATE_ENABLED;
    /* 手册没有单独的运行状态位，这里仅根据当前速度给出“运行中”推断。 */
    if (velocity_raw != 0) {
        next.state_flags |= MOTOR_STATE_RUNNING | MOTOR_STATE_BUSY;
    }
    /* 实际速度为 0 只表示当前速度反馈为 0，不代表目标已经到达。 */
    if (alarm != 0U) next.state_flags |= MOTOR_STATE_FAULT;

    /* 整个状态快照读取成功后，才同步设备反馈缓存及其有效位。 */
    self->cached_position = position;
    self->cached_actual_velocity = next.velocity;
    self->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_POSITION |
                                MOTOR_ERA_CACHE_VALID_ACTUAL_VELOCITY;
    *status = next;
    return MOTOR_OK;
}
/* 时代电机相对位置命令使用手册规定的设备原生位置计数。 */
static int era_move_relative(struct motor_base *me, int64_t position)
{
    if (position < INT32_MIN || position > INT32_MAX) return MOTOR_ERR_RANGE;
    int ret = motor_era_protocol_write_relative_position(container_of(me, struct motor_era, base), (int32_t)position);
    return ret;
}
/* 绝对位置命令使用多圈绝对位置的设备原生单位。 */
static int era_move_absolute(struct motor_base *me, int64_t position)
{
    if (position < INT32_MIN || position > INT32_MAX) return MOTOR_ERR_RANGE;
    int ret = motor_era_protocol_write_absolute_position(container_of(me, struct motor_era, base), (int32_t)position);
    return ret;
}
static int era_set_velocity(struct motor_base *me, int32_t velocity)
{
    struct motor_era *self = container_of(me, struct motor_era, base);

    if (velocity < 0 || velocity > 3000) return MOTOR_ERR_RANGE;
    return era_write_target_velocity(self, velocity);
}
static int era_get_velocity(struct motor_base *me, int32_t *velocity)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    int16_t raw;
    int ret = era_read_s16(self, ERA_REG_REAL_SPEED, &raw);
    if (ret == MOTOR_OK) {
        /* 设备原始值为 0.1 r/min，公共接口返回手册定义的 r/min。 */
        *velocity = (int32_t)raw / 10;
        self->cached_actual_velocity = *velocity;
        self->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_ACTUAL_VELOCITY;
    }
    return ret;
}
static int era_set_acceleration(struct motor_base *me, uint32_t acceleration)
{
    /* YZ-AIM 手册规定加速度范围为 0..60098 (r/min)/s。 */
    if (acceleration > 60098U) return MOTOR_ERR_RANGE;
    return era_write(container_of(me, struct motor_era, base), ERA_REG_ACCELERATION, (uint16_t)acceleration);
}
static int era_home(struct motor_base *me)
{
    /* 特殊功能 1：自动回机械原点；是否保存参数由调用者决定。 */
    return motor_era_set_special_function(container_of(me, struct motor_era, base), 1U);
}
static int era_get_position(struct motor_base *me, int64_t *position)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    int32_t value;
    int ret = era_read_position(self, &value);
    if (ret == MOTOR_OK) {
        *position = value;
        self->cached_position = value;
        self->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_POSITION;
    }
    return ret;
}
static int era_get_encoder_position(struct motor_base *me, int64_t *position)
{
    /* YZ-AIM 对外提供的是多圈绝对位置；这里将它作为编码器位置反馈。 */
    return era_get_position(me, position);
}
static int era_get_current(struct motor_base *me, int32_t *current)
{
    uint16_t raw; int ret = era_read(container_of(me, struct motor_era, base), ERA_REG_CURRENT, &raw);
    if (ret == MOTOR_OK) *current = raw;
    return ret;
}
static int era_get_temperature(struct motor_base *me, int32_t *temperature)
{
    uint16_t raw; int ret = era_read(container_of(me, struct motor_era, base), ERA_REG_TEMPERATURE, &raw);
    if (ret == MOTOR_OK) *temperature = raw;
    return ret;
}
static int era_get_alarm(struct motor_base *me, uint32_t *alarm)
{
    uint16_t raw; int ret = era_read(container_of(me, struct motor_era, base), ERA_REG_ALARM, &raw);
    if (ret == MOTOR_OK) *alarm = raw;
    return ret;
}
static int era_set_mode(struct motor_base *me, uint32_t mode)
{
    return motor_era_set_special_function(container_of(me, struct motor_era, base), mode);
}
static int era_get_mode(struct motor_base *me, uint32_t *mode)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    uint16_t raw; int ret = era_read(self, ERA_REG_SPECIAL, &raw);
    if (ret == MOTOR_OK) {
        *mode = raw;
        self->cached_special_function = raw;
        self->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_SPECIAL_FUNCTION;
    }
    return ret;
}
static int era_save(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    int16_t velocity_raw;
    int ret;

    /* 手册要求电机停止后连续写两次 1，才真正保存参数。 */
    ret = era_read_s16(self, ERA_REG_REAL_SPEED, &velocity_raw);
    if (ret != MOTOR_OK) return ret;
    if (velocity_raw != 0) return MOTOR_ERR_BUSY;

    ret = era_write(self, ERA_REG_SAVE, 1U);
    if (ret == MOTOR_OK) ret = era_write(self, ERA_REG_SAVE, 1U);
    return ret;
}
static int era_read_parameter(struct motor_base *me, uint16_t address, uint32_t *value)
{
    uint16_t raw; int ret = era_read(container_of(me, struct motor_era, base), address, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return ret;
}
static int era_write_parameter(struct motor_base *me, uint16_t address, uint32_t value)
{
    if (value > 0xffffU) return MOTOR_ERR_RANGE;
    return era_write(container_of(me, struct motor_era, base), address, (uint16_t)value);
}

static int era_special_function_is_valid(uint32_t function)
{
    /* 0、1、2、3、4、5、8 为固定功能，10..32768 为自动角度范围。 */
    return function <= 5U || function == 8U || (function >= 10U && function <= 32768U);
}

/* 专用功能值只有写入成功后才更新软件缓存。 */
static int motor_era_set_special_function(struct motor_era *motor, uint32_t function)
{
    int ret;

    if (motor == NULL) return MOTOR_ERR_INVALID;
    if (!era_special_function_is_valid(function)) return MOTOR_ERR_RANGE;

    ret = era_write(motor, ERA_REG_SPECIAL, (uint16_t)function);
    if (ret == MOTOR_OK) {
        motor->cached_special_function = function;
        motor->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_SPECIAL_FUNCTION;
    }
    return ret;
}
static int motor_era_set_multiturn_zero(struct motor_era *motor)
{
    int ret;
    if (motor == NULL) return MOTOR_ERR_INVALID;
    /* 手册规定先写 60006，再写 60016 触发多圈零点设置。 */
    ret = era_write(motor, ERA_REG_GEAR_NUMERATOR, 60006U);
    if (ret == MOTOR_OK) ret = era_write(motor, ERA_REG_GEAR_NUMERATOR, 60016U);
    return ret;
}

static const struct motor_ops era_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE | MOTOR_CAP_STOP,
    .init = era_init_op, .deinit = NULL, .enable = era_enable, .disable = era_disable,
    .stop = era_stop, .quick_stop = NULL, .reset = NULL, .clear_fault = NULL,
};
static const struct motor_motion_ops era_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_SET_VELOCITY | MOTOR_CAP_SET_ACCELERATION |
                       MOTOR_CAP_HOME,
    .move_relative = era_move_relative, .move_absolute = era_move_absolute,
    .set_velocity = era_set_velocity,
    .set_acceleration = era_set_acceleration, .set_deceleration = NULL,
    .home = era_home,
};
static const struct motor_feedback_ops era_feedback_ops = {
    .capability_mask = MOTOR_CAP_GET_POSITION | MOTOR_CAP_GET_ENCODER_POSITION |
                       MOTOR_CAP_GET_VELOCITY | MOTOR_CAP_GET_CURRENT |
                       MOTOR_CAP_GET_TEMPERATURE | MOTOR_CAP_GET_ALARM |
                       MOTOR_CAP_GET_STATUS,
    .get_position = era_get_position, .get_encoder_position = era_get_encoder_position,
    .get_velocity = era_get_velocity, .get_current = era_get_current,
    .get_temperature = era_get_temperature, .get_alarm = era_get_alarm,
    .get_status = era_status,
};
static const struct motor_config_ops era_config_ops = {
    .capability_mask = MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE |
                       MOTOR_CAP_SAVE_PARAMETERS | MOTOR_CAP_READ_PARAMETER |
                       MOTOR_CAP_WRITE_PARAMETER,
    .set_mode = era_set_mode, .get_mode = era_get_mode, .save_parameters = era_save,
    .read_parameter = era_read_parameter, .write_parameter = era_write_parameter,
};

/* 创建时代电机对象并绑定共享总线，寄存器访问仍由 ops 回调完成。 */
int motor_era_init(struct motor_era *motor, const char *name,
                   const struct motor_modbus_endpoint *endpoint)
{
    if (motor == NULL || name == NULL || endpoint == NULL || endpoint->bus == NULL) return MOTOR_ERR_INVALID;
    /* 禁止在活动对象上覆盖共享总线端点或缓存状态。 */
    if (motor->base.is_constructed || motor->base.mutex != NULL) return MOTOR_ERR_BUSY;
    motor->endpoint = *endpoint;
    motor->cached_target_velocity = 0;
    motor->cached_actual_velocity = 0;
    motor->cached_position = 0;
    motor->cached_special_function = 0;
    motor->cache_valid_fields = 0U;
    return motor_base_init(&motor->base, name, &era_ops,
                           &era_motion_ops, &era_feedback_ops, &era_config_ops);
}

