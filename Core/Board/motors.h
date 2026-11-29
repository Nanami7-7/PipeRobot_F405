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
#include "motor_modbus.h"
#include "motor_stepper.h"


/* Board 层集中保存实例身份；寄存器映射仍由具体驱动维护。 */
/* 板级配置只保存实例身份和总线归属，不复制设备寄存器映射。 */
struct motor_board_config {
    const char *name;
    struct motor_modbus_endpoint endpoint;
    struct motor_stepper_config stepper_config;
};

#ifdef __cplusplus
extern "C" {
#endif

extern struct motor_base *g_motor_stepper_1;
extern struct motor_base *g_motor_stepper_2;
extern struct motor_base *g_motor_era;

/* Initialize the shared RS485/Modbus bus, then attempt each axis once. */
int motors_board_init(void);

/*
 * Initialize one logical axis (1..3). The shared bus is initialized lazily;
 * an offline axis remains NULL and may be retried by the motor task later.
 */
int motors_board_init_axis(uint8_t logical_axis);
/* Debug bring-up: probe slave IDs 1..count and store the raw modbus_bus
 * return codes (0 = answered) into rc_out[count].  One-shot diagnostics. */
void motors_board_debug_scan(int32_t *rc_out, uint8_t count);
/* Debug bring-up: read PUSI configuration/status registers for one slave. */
void motors_board_debug_read_km(uint8_t slave, int32_t *rc_out,
                                uint32_t *val_out, uint8_t count);
void motors_board_debug_read_era(uint8_t slave, int32_t *rc_out,
                                 uint32_t *val_out, uint8_t count);

/* 按输出角度做一次相对运动（换算成电机计数后调用 motor_move_relative_degrees）。 */
int motors_move_relative_degrees(uint8_t logical_axis, int32_t degrees);

/* 调用前必须停止所有使用电机和共享总线的任务。 */
int motors_board_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORS_BOARD_H */
