/**
 * @file    motor_era.h
 * @brief   时代电机 YZ-AIM 驱动对象和专用操作声明。
 *
 * 公共能力通过 motor_base 暴露；多圈零点、特殊功能以及专用功能码操作
 * 保留在本驱动的扩展接口中。
 */
#ifndef MOTOR_ERA_H
#define MOTOR_ERA_H

#include <stdint.h>
#include "motor_base.h"
#include "motor_modbus.h"


/* 时代电机具体对象；专用缓存不放入公共 motor_base，避免污染基类。 */
struct motor_era {
    /* 公共基类句柄和分组 ops 表。 */
    struct motor_base base;
    /* Modbus 通信端点：共享总线对象和本设备从站地址。 */
    struct motor_modbus_endpoint endpoint;
    /* 最近一次确认成功的速度，单位为手册规定的 r/min。 */
    int32_t cached_velocity;
    /* 最近一次确认成功的多圈位置/脉冲计数。 */
    int32_t cached_position;
    /* 最近一次确认成功的设备专用功能值。 */
    uint32_t cached_special_function;
    /* 缓存有效性位，不能用缓存数值是否为 0 来判断数据是否有效。 */
    uint32_t cache_valid_fields;
};

int motor_era_init(struct motor_era *motor, const char *name,
                   const struct motor_modbus_endpoint *endpoint);

/* 时代电机专用功能：参数仍使用手册规定的设备原生值。 */
int motor_era_set_special_function(struct motor_era *motor, uint32_t function);
int motor_era_set_multiturn_zero(struct motor_era *motor);
int motor_era_send_relative_position(struct motor_era *motor, int32_t position);
int motor_era_send_absolute_position(struct motor_era *motor, int32_t position);

#endif /* MOTOR_ERA_H */
