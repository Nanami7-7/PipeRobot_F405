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


#endif /* MOTOR_ERA_H */
