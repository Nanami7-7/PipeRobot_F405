/**
 * @file    motor_stepper.h
 * @brief   PMC006B6 步进电机驱动对象声明。
 *
 * 驱动保存共享 Modbus 总线和少量已确认的缓存值；寄存器映射及通信细节
 * 隐藏在 motor_stepper.c 中，业务层不应直接访问这些寄存器。
 */
#ifndef MOTOR_STEPPER_H
#define MOTOR_STEPPER_H

#include <stdint.h>
#include "motor_base.h"
#include "motor_modbus.h"


/* PMC006B6 的具体对象：公共基类必须放在首成员，便于 container_of 转换。 */
struct motor_stepper {
    /* 公共基类句柄和 ops 表。 */
    struct motor_base base;
    /* Modbus 通信端点：共享总线对象和本设备从站地址。 */
    struct motor_modbus_endpoint endpoint;
    /* 最近一次确认成功的速度缓存，单位为 PMC006B6 原生 pps。 */
    int32_t cached_velocity;
    /* 最近一次确认成功的位置缓存，单位为控制器原生位置计数。 */
    int64_t cached_position;
    /* 最近一次确认成功的工作模式。 */
    uint32_t cached_mode;
    /* 缓存有效性位，不能用缓存数值是否为 0 来判断数据是否有效。 */
    uint32_t cache_valid_fields;
};

int motor_stepper_init(struct motor_stepper *motor, const char *name,
                       const struct motor_modbus_endpoint *endpoint);

#endif /* MOTOR_STEPPER_H */
