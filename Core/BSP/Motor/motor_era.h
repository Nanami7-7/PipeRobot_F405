/**
 * @file    motor_era.h
 * @brief   时代电机 YZ-AIM 驱动对象声明。
 *
 * 公共能力通过 motor_base 暴露；多圈零点、特殊功能以及专用功能码实现
 * 保留在驱动内部，不向 Board 层或普通业务层暴露。
 */
#ifndef MOTOR_ERA_H
#define MOTOR_ERA_H

#include <stdint.h>
#include "motor_base.h"
#include "motor_modbus.h"


/*
 * 时代电机专用缓存有效位。
 *
 * 目标速度和实际速度必须分别记录：目标速度来自最近一次成功写入，
 * 实际速度来自 0x10 反馈读取，二者即使数值相同也不能互相替代。
 */
#define MOTOR_ERA_CACHE_VALID_POSITION        (UINT32_C(1) << 0)
#define MOTOR_ERA_CACHE_VALID_TARGET_VELOCITY    (UINT32_C(1) << 1)
#define MOTOR_ERA_CACHE_VALID_ACTUAL_VELOCITY    (UINT32_C(1) << 2)
#define MOTOR_ERA_CACHE_VALID_SPECIAL_FUNCTION (UINT32_C(1) << 3)

/* 时代电机具体对象；专用缓存不放入公共 motor_base，避免污染基类。 */
struct motor_era {
    /* 公共基类句柄和分组 ops 表。 */
    struct motor_base base;
    /* Modbus 通信端点：共享总线对象和本设备从站地址。 */
    struct motor_modbus_endpoint endpoint;
    /* 最近一次确认成功的目标速度，单位为手册规定的整数 r/min。 */
    int32_t cached_target_velocity;
    /* 最近一次从 0x10 反馈读取成功的实际速度，单位为整数 r/min。 */
    int32_t cached_actual_velocity;
    /* 最近一次确认成功的多圈位置/脉冲计数。 */
    int32_t cached_position;
    /* 最近一次确认成功的设备专用功能值。 */
    uint32_t cached_special_function;
    /* 缓存有效性位，不能用缓存数值是否为 0 来判断数据是否有效。 */
    uint32_t cache_valid_fields;
    /* 电机圈数 : 输出圈数（减速比），用于把输出角度换算成电机脉冲。
     * 2026-10-22 实测：打磨头转 90° 走 73773 脉冲 → 36:1。 */
    uint16_t reduction_num;
    uint16_t reduction_den;
    /* 软限位：允许的最大绝对角度（度）；<=0 表示不限位。 */
    int32_t limit_degrees;
};

/* 默认电子齿轮（32768:8192）下，电机一圈 = 8192 指令脉冲。 */
#define MOTOR_ERA_PULSES_PER_REV 8192U

int motor_era_init(struct motor_era *motor, const char *name,
                   const struct motor_modbus_endpoint *endpoint);


#endif /* MOTOR_ERA_H */
