/**
 * @file    motors.h
 * @brief   板级电机实例和公共句柄。
 *
 * Board 层负责创建共享总线和具体驱动对象；上层只接收 motor_base 指针，
 * 不需要知道对象的实际结构体布局。
 */
#ifndef MOTORS_BOARD_H
#define MOTORS_BOARD_H

#include <stdint.h>
#include "motor_base.h"

struct modbus_bus;

/* Board 层集中保存实例身份；寄存器映射仍由具体驱动维护。 */
/* 板级配置只保存实例身份和总线归属，不复制设备寄存器映射。 */
struct motor_board_config {
    const char *name;
    uint8_t slave_id;
    struct modbus_bus *bus;
};

#ifdef __cplusplus
extern "C" {
#endif

extern struct motor_base *g_motor_stepper_1;
extern struct motor_base *g_motor_stepper_2;
extern struct motor_base *g_motor_era;

int motors_board_init(void);
int motors_board_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORS_BOARD_H */
