#ifndef MOTORS_BOARD_H
#define MOTORS_BOARD_H

#include <stdint.h>
#include "motor_base.h"

struct modbus_bus;

/* Board 层集中保存实例身份；寄存器映射仍由具体驱动维护。 */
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
