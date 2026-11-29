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
#define ERA_REG_MODBUS_ENABLE  ((uint16_t)0x00U)
#define ERA_REG_ENABLE          ((uint16_t)0x01U)
#define ERA_REG_TARGET_SPEED    ((uint16_t)0x02U)
/* 位置移动前 0x02 目标速度(RAM,上电为0)未设时写的默认最大速度 r/min。 */
#define MOTOR_ERA_DEFAULT_VELOCITY 300
/* 软限位容差（计数）：覆盖零点偏移/抖动，约 1.25°（1024 脉冲）。 */
#define MOTOR_ERA_LIMIT_TOLERANCE_COUNTS 1024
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

/*
 * 确保 0x00 (Modbus 使能) = 1。
 *
 * 该寄存器上电默认是 0，而且驱动器在掉电/复位后会自己清回 0；此时位置命令
 * (0x78/0x7B)、目标速度写入和使能写入都会被设备拒绝，表现就是"轴 3 有时
 * 突然不响应"。固件原先只在 era_init_op() 里写过一次，一旦驱动器中途复位
 * 就不会再补写——这正是现场时好时坏的来源。
 *
 * 因此每个会改动设备状态的命令执行前都确认一次：读到 1 就直接通过，
 * 读到 0 就写 1 并读回确认，最多 attempts 轮。
 */
static int era_ensure_modbus_enable(struct motor_era *self, unsigned attempts)
{
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    for (attempt = 0U; attempt < attempts; ++attempt) {
        uint16_t value = 0U;

        ret = era_read(self, ERA_REG_MODBUS_ENABLE, &value);
        if (ret == MOTOR_OK && value == 1U) {
            return MOTOR_OK;
        }
        if (ret == MOTOR_OK) {
            /* 被驱动器清掉了：重新置 1，下一轮读回确认。 */
            ret = era_write(self, ERA_REG_MODBUS_ENABLE, 1U);
        }
        if ((ret != MOTOR_OK) && (ret != MOTOR_ERR_IO) &&
            (ret != MOTOR_ERR_TIMEOUT) && (ret != MOTOR_ERR_BUSY) &&
            (ret != MOTOR_ERR_PROTOCOL)) {
            return ret;
        }
    }
    return (ret == MOTOR_OK) ? MOTOR_ERR_PROTOCOL : ret;
}

/* 公共初始化回调只确认总线可用，不提前修改使能或运行状态。 */
static int era_init_op(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    if (!modbus_bus_is_initialized(self->endpoint.bus)) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    /* 上电默认 0x00(Modbus 使能)=0，会禁止位置命令(0x78/0x7B)；
     * 初始化时置 1。总线偶发丢包会让写失败，这里重试并读回确认。
     * 运行期的掉电/复位同样会把它清回 0，由各命令入口再次确认。 */
    (void)era_ensure_modbus_enable(self, 5U);
    return MOTOR_OK;
}
static int era_enable(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);

    (void)era_ensure_modbus_enable(self, 3U);
    return era_write(self, ERA_REG_ENABLE, 1U);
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
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    /* 停止属于安全操作，写目标速度 0 幂等；总线被状态轮询占满时单次写会
     * 偶发超时，这里重试几次，避免 STOP/STOP_ALL 对轴 3 报 0x0009。 */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        ret = era_write_target_velocity(self, 0);
        if (ret == MOTOR_OK || !(ret == MOTOR_ERR_TIMEOUT ||
                                 ret == MOTOR_ERR_IO ||
                                 ret == MOTOR_ERR_PROTOCOL)) {
            break;
        }
    }
    return ret;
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
/* 确保 0x02 目标速度非 0。
 *
 * 该寄存器是 RAM，上电为 0；速度为 0 时位置命令会被接受但电机不走。
 * 与 0x00 同理，只看影子缓存不够：设备侧可能被复位清 0，而缓存仍非 0。 */
static void era_ensure_target_velocity(struct motor_era *self)
{
    uint16_t speed = 0U;

    if ((era_read(self, ERA_REG_TARGET_SPEED, &speed) == MOTOR_OK) &&
        (speed != 0U)) {
        self->cached_target_velocity = (int32_t)speed;
        self->cache_valid_fields |= MOTOR_ERA_CACHE_VALID_TARGET_VELOCITY;
        return;
    }
    (void)era_write_target_velocity(self, MOTOR_ERA_DEFAULT_VELOCITY);
}

/* 时代电机相对位置命令使用手册规定的设备原生位置计数。 */
static int era_move_relative(struct motor_base *me, int64_t position)
{
    struct motor_era *self = container_of(me, struct motor_era, base);

    if (position < INT32_MIN || position > INT32_MAX) return MOTOR_ERR_RANGE;
    /* 驱动器掉电/复位会把 0x00 清 0，那样位置命令会被拒绝；
     * 命令前确认 Modbus 使能，避免"轴 3 有时不动"。 */
    (void)era_ensure_modbus_enable(self, 3U);
    era_ensure_target_velocity(self);
    return motor_era_protocol_write_relative_position(self, (int32_t)position);
}
/* 绝对位置命令使用多圈绝对位置的设备原生单位。 */
static int era_move_absolute(struct motor_base *me, int64_t position)
{
    struct motor_era *self = container_of(me, struct motor_era, base);

    if (position < INT32_MIN || position > INT32_MAX) return MOTOR_ERR_RANGE;
    (void)era_ensure_modbus_enable(self, 3U);
    era_ensure_target_velocity(self);
    return motor_era_protocol_write_absolute_position(self, (int32_t)position);
}

/* 输出角度 -> 电机脉冲计数（按减速比 + 默认电子齿轮 8192 脉冲/圈）。 */
static int64_t era_degrees_to_counts(const struct motor_era *self, int32_t degrees)
{
    int64_t num;
    int64_t den;

    num = (int64_t)degrees * MOTOR_ERA_PULSES_PER_REV *
          (int64_t)self->reduction_num;
    den = 360 * (int64_t)self->reduction_den;
    if (num >= 0) {
        num += den / 2;
    } else {
        num -= den / 2;
    }
    return num / den;
}

/* 软限位：把 limit_degrees 换算成计数；<=0 或未配减速比时返回 0（不限位）。 */
static int64_t era_limit_counts(const struct motor_era *self)
{
    if (self->limit_degrees <= 0 || self->reduction_num == 0U ||
        self->reduction_den == 0U) {
        return 0;
    }
    return era_degrees_to_counts(self, self->limit_degrees);
}

static int era_move_relative_degrees(struct motor_base *me, int32_t degrees)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    int64_t counts;
    int64_t limit;

    if (self->reduction_num == 0U || self->reduction_den == 0U) {
        return MOTOR_ERR_RANGE;
    }
    limit = era_limit_counts(self);
    counts = era_degrees_to_counts(self, degrees);
    if (counts == 0) {
        return MOTOR_ERR_RANGE;
    }
    if (limit > 0) {
        int32_t pos;
        int64_t target;

        if (era_read_position(self, &pos) != MOTOR_OK) {
            return MOTOR_ERR_IO;
        }
        target = (int64_t)pos + counts;
        if (target > limit + MOTOR_ERA_LIMIT_TOLERANCE_COUNTS ||
            target < -limit - MOTOR_ERA_LIMIT_TOLERANCE_COUNTS) {
            return MOTOR_ERR_RANGE;
        }
    }
    if (counts < INT32_MIN || counts > INT32_MAX) {
        return MOTOR_ERR_RANGE;
    }
    return era_move_relative(me, counts);
}

static int era_move_absolute_degrees(struct motor_base *me, int32_t degrees)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    int64_t counts;
    int64_t limit;

    if (self->reduction_num == 0U || self->reduction_den == 0U) {
        return MOTOR_ERR_RANGE;
    }
    limit = era_limit_counts(self);
    counts = era_degrees_to_counts(self, degrees);
    if (limit > 0 && (counts > limit + MOTOR_ERA_LIMIT_TOLERANCE_COUNTS ||
                      counts < -limit - MOTOR_ERA_LIMIT_TOLERANCE_COUNTS)) {
        return MOTOR_ERR_RANGE;
    }
    if (counts < INT32_MIN || counts > INT32_MAX) {
        return MOTOR_ERR_RANGE;
    }
    return era_move_absolute(me, counts);
}
static int era_set_velocity(struct motor_base *me, int32_t velocity)
{
    struct motor_era *self = container_of(me, struct motor_era, base);

    if (velocity < 0 || velocity > 3000) return MOTOR_ERR_RANGE;
    /* 0x00 被驱动器清 0 时目标速度写入同样会被拒绝。 */
    (void)era_ensure_modbus_enable(self, 3U);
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

/* 通信回零：把当前多圈位置设为 0。
 * 该驱动器 0x06 写响应可能被判 PROTOCOL 而写实际生效，失败时读回位置确认。 */
static int era_set_zero(struct motor_base *me)
{
    struct motor_era *self = container_of(me, struct motor_era, base);
    int32_t pos;
    int ret = motor_era_set_multiturn_zero(self);

    if (ret != MOTOR_OK) {
        if (era_read_position(self, &pos) == MOTOR_OK && pos >= -10 && pos <= 10) {
            return MOTOR_OK;
        }
    }
    return ret;
}

static const struct motor_ops era_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE | MOTOR_CAP_STOP,
    .init = era_init_op, .deinit = NULL, .enable = era_enable, .disable = era_disable,
    .stop = era_stop, .quick_stop = NULL, .reset = NULL, .clear_fault = NULL,
};
static const struct motor_motion_ops era_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_MOVE_RELATIVE_DEGREES |
                       MOTOR_CAP_MOVE_ABSOLUTE_DEGREES |
                       MOTOR_CAP_SET_VELOCITY | MOTOR_CAP_SET_ACCELERATION |
                       MOTOR_CAP_HOME,
    .move_relative = era_move_relative, .move_absolute = era_move_absolute,
    .move_relative_degrees = era_move_relative_degrees,
    .move_absolute_degrees = era_move_absolute_degrees,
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
                       MOTOR_CAP_SET_ZERO |
                       MOTOR_CAP_SAVE_PARAMETERS | MOTOR_CAP_READ_PARAMETER |
                       MOTOR_CAP_WRITE_PARAMETER,
    .set_mode = era_set_mode, .get_mode = era_get_mode, .save_parameters = era_save,
    .set_zero = era_set_zero,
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

