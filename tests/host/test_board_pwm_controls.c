/* Exercise the real board adapter with timer/GPIO fakes; no hardware access. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BOARD_PWM_CONFIG_H
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_CHANNEL_3 8U
#define TIM_CHANNEL_4 12U
#define TIM_CR1_UDIS 2U
#define TIM_EGR_UG 1U
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define HAL_OK 0
#define HAL_ERROR 1

typedef struct { uint32_t CR1, EGR, ARR, ccr[4]; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint16_t pins; } GPIO_TypeDef;
static TIM_TypeDef grinder_regs, vehicle_regs;
static TIM_HandleTypeDef grinder_timer = {&grinder_regs}, vehicle_timer = {&vehicle_regs};
static GPIO_TypeDef direction_pins;
static int fail_start = -1;
static unsigned start_mask, stop_mask, compare_writes;
static bool check_direction_zero;
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->Instance->ARR)
static void fake_compare(TIM_HandleTypeDef *t, uint32_t ch, uint32_t value)
{
    assert(t->Instance->CR1 & TIM_CR1_UDIS);
    t->Instance->ccr[ch / 4] = value;
    ++compare_writes;
}
#define __HAL_TIM_SET_COMPARE(t, ch, value) fake_compare(t, ch, value)
static int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t ch)
{
    (void)t;
    start_mask |= 1U << (ch / 4);
    return (int)ch == fail_start ? HAL_ERROR : HAL_OK;
}
static int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t, uint32_t ch)
{
    (void)t;
    stop_mask |= 1U << (ch / 4);
    return HAL_OK;
}
static void HAL_GPIO_WritePin(GPIO_TypeDef *gpio, uint16_t pin, int level)
{
    if (check_direction_zero) {
        assert(vehicle_regs.ccr[2] == 0 && vehicle_regs.ccr[3] == 0);
        assert(vehicle_regs.EGR == TIM_EGR_UG);
    }
    if (level) gpio->pins |= pin;
    else gpio->pins &= (uint16_t)~pin;
    assert((gpio->pins & 3U) != 3U);
    assert((gpio->pins & 12U) != 12U);
}
static uint32_t HAL_GetTick(void) { return 0; }
#define BOARD_GRINDER_PWM_VERIFIED 1
#define BOARD_VEHICLE_PWM_VERIFIED 1
#define BOARD_GRINDER_TIMER (&grinder_timer)
#define BOARD_GRINDER_CHANNEL TIM_CHANNEL_3
#define BOARD_GRINDER_A_PORT (&direction_pins)
#define BOARD_GRINDER_B_PORT (&direction_pins)
#define BOARD_GRINDER_A_PIN 16U
#define BOARD_GRINDER_B_PIN 32U
#define BOARD_VEHICLE_TIMER (&vehicle_timer)
#define BOARD_VEHICLE_CHANNEL0 TIM_CHANNEL_3
#define BOARD_VEHICLE_CHANNEL1 TIM_CHANNEL_4
#define BOARD_VEHICLE_A0_PORT (&direction_pins)
#define BOARD_VEHICLE_B0_PORT (&direction_pins)
#define BOARD_VEHICLE_A1_PORT (&direction_pins)
#define BOARD_VEHICLE_B1_PORT (&direction_pins)
#define BOARD_VEHICLE_A0_PIN 1U
#define BOARD_VEHICLE_B0_PIN 2U
#define BOARD_VEHICLE_A1_PIN 4U
#define BOARD_VEHICLE_B1_PIN 8U
#define BOARD_DIRECTION_GUARD_MS 100U
#define BOARD_VEHICLE_INVERT_A false
#define BOARD_VEHICLE_INVERT_B true
#include "../../Core/Board/board_pwm_controls.c"
struct fake_semaphore { int unused; };
static struct fake_semaphore semaphore;
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &semaphore; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t ticks) { (void)m; (void)ticks; return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t m) { (void)m; return pdTRUE; }

static void reset_board(void)
{
    memset(&vehicle_regs, 0, sizeof(vehicle_regs));
    vehicle_regs.ARR = 4199;
    grinder_regs.ARR = 4199;
    direction_pins.pins = 0;
    vehicle_bridge.started = false;
    vehicle_bridge.pending = false;
    vehicle_bridge.direction[0] = vehicle_bridge.direction[1] = 0;
    start_mask = stop_mask = compare_writes = 0;
    fail_start = -1;
    check_direction_zero = false;
}
static void test_dual_pwm_commit_and_brake(void)
{
    reset_board();
    assert(configured(&vehicle_bridge));
    assert(drive(&vehicle_bridge, 0, 1, 350) == MOTOR_OK);
    assert(start_mask == 12);
    assert(vehicle_regs.ccr[2] == 0 && vehicle_regs.ccr[3] == 0);
    check_direction_zero = true;
    assert(drive(&vehicle_bridge, 1, 2, 350) == MOTOR_OK);
    check_direction_zero = false;
    assert(vehicle_regs.ccr[2] == 1470 && vehicle_regs.ccr[3] == 1470);
    assert(direction_pins.pins == 9);
    assert(!(vehicle_regs.CR1 & TIM_CR1_UDIS));
    for (uint16_t duty = 0; duty <= 1000; ++duty) {
        assert(drive(&vehicle_bridge, 0, 1, duty) == MOTOR_OK);
        assert(drive(&vehicle_bridge, 1, 2, duty) == MOTOR_OK);
        assert(vehicle_regs.ccr[2] == (4200U * duty) / 1000);
        assert(vehicle_regs.ccr[3] == vehicle_regs.ccr[2]);
    }
    check_direction_zero = true;
    assert(safe(&vehicle_bridge, 1) == MOTOR_OK);
    assert(direction_pins.pins == 0 && !vehicle_bridge.pending);
}
static void test_second_pwm_start_failure_and_invalid_mapping(void)
{
    reset_board();
    fail_start = TIM_CHANNEL_4;
    assert(drive(&vehicle_bridge, 0, 1, 500) == MOTOR_ERR_IO);
    assert(vehicle_regs.ccr[2] == 0 && vehicle_regs.ccr[3] == 0);
    assert(start_mask == 12 && stop_mask == 4 && !vehicle_bridge.started);
    assert(!vehicle_bridge.pending && direction_pins.pins == 0);
    fail_start = -1;
    assert(drive(&vehicle_bridge, 0, 1, 500) == MOTOR_OK);
    unsigned writes = compare_writes;
    assert(drive(&vehicle_bridge, 1, 2, 501) == MOTOR_ERR_INVALID);
    assert(compare_writes == writes && vehicle_regs.ccr[2] == 0 && vehicle_regs.ccr[3] == 0);
    assert(safe(&vehicle_bridge, 0) == MOTOR_OK);
    struct bridge invalid = vehicle_bridge;
    invalid.channel[1] = invalid.channel[0];
    assert(!configured(&invalid));
    invalid = vehicle_bridge;
    invalid.timer = &grinder_timer;
    assert(!configured(&invalid));
    invalid = vehicle_bridge;
    invalid.channel[1] = 99;
    assert(!configured(&invalid));
}
int main(void)
{
    test_dual_pwm_commit_and_brake();
    test_second_pwm_start_failure_and_invalid_mapping();
    puts("board dual PWM controls: PASS");
    return 0;
}
