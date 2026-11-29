#ifndef BOARD_PWM_CONTROLS_H
#define BOARD_PWM_CONTROLS_H
#include "dc_motor.h"
#include "vehicle_drive.h"
/* Call once after GPIO/timer init, before starting the host runtime. */
void board_pwm_controls_init(uint32_t now_ms);
struct dc_motor *board_pwm_grinder(void);
struct vehicle_drive *board_pwm_vehicle(void);
#endif
