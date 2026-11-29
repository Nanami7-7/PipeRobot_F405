#ifndef BOARD_PWM_CONFIG_H
#define BOARD_PWM_CONFIG_H
#include <stddef.h>
#include "tim.h"
/* Header mapping is selected; verify wiring before setting either switch to 1.
 * GPIOs must be configured push-pull, initially low, by CubeMX.
 * Grinder: PB0/TIM3_CH3, direction PA4/PA5 (lower header).
 * Vehicle: PB8/TIM4_CH3, PB9/TIM4_CH4, direction PC0/PC1/PC2/PC3
 * (upper header). Both timers are configured for 20 kHz, initially zero duty.
 * Vehicle uses two distinct channels of its own timer, one pin per PWM input.
 * Both channels use the same frequency, polarity and duty; enable CCR preload.
 * Do not reuse flash CS PB12, UART pins, or the grinder PWM for the vehicle. */
#define BOARD_GRINDER_PWM_VERIFIED 1
#define BOARD_VEHICLE_PWM_VERIFIED 1
#define BOARD_DIRECTION_GUARD_MS 100U
#define BOARD_VEHICLE_INVERT_A false
#define BOARD_VEHICLE_INVERT_B true
/* Motor direction inputs A/B: 00=brake, 10/01=drive, never 11.
 * COAST is unsupported until a separate enable input/truth table is verified. */
#define BOARD_GRINDER_TIMER (&htim3)
#define BOARD_GRINDER_CHANNEL TIM_CHANNEL_3
#define BOARD_GRINDER_A_PORT GPIOA
#define BOARD_GRINDER_A_PIN GPIO_PIN_4
#define BOARD_GRINDER_B_PORT GPIOA
#define BOARD_GRINDER_B_PIN GPIO_PIN_5
#define BOARD_VEHICLE_TIMER (&htim4)
#define BOARD_VEHICLE_CHANNEL0 TIM_CHANNEL_3
#define BOARD_VEHICLE_CHANNEL1 TIM_CHANNEL_4
#define BOARD_VEHICLE_A0_PORT GPIOC
#define BOARD_VEHICLE_A0_PIN GPIO_PIN_0
#define BOARD_VEHICLE_B0_PORT GPIOC
#define BOARD_VEHICLE_B0_PIN GPIO_PIN_1
#define BOARD_VEHICLE_A1_PORT GPIOC
#define BOARD_VEHICLE_A1_PIN GPIO_PIN_2
#define BOARD_VEHICLE_B1_PORT GPIOC
#define BOARD_VEHICLE_B1_PIN GPIO_PIN_3
#endif
