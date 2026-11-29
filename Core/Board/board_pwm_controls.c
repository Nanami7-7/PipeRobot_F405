#include "board_pwm_controls.h"
#include "board_pwm_config.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <stddef.h>

struct bridge {
    TIM_HandleTypeDef *timer;
    uint32_t channel[2];
    GPIO_TypeDef *a[2], *b[2];
    uint16_t ap[2], bp[2];
    bool verified, started;
    uint8_t count, pending_direction, direction[2];
    uint16_t pending_duty;
    bool pending;
    SemaphoreHandle_t mutex;
};
static struct dc_motor grinder;
static struct vehicle_drive vehicle;
static struct bridge grinding_bridge = {
    .timer = BOARD_GRINDER_TIMER, .channel = {BOARD_GRINDER_CHANNEL},
    .a = {BOARD_GRINDER_A_PORT}, .b = {BOARD_GRINDER_B_PORT},
    .ap = {BOARD_GRINDER_A_PIN}, .bp = {BOARD_GRINDER_B_PIN},
    .verified = BOARD_GRINDER_PWM_VERIFIED, .count = 1
};
static struct bridge vehicle_bridge = {
    .timer = BOARD_VEHICLE_TIMER, .channel = {BOARD_VEHICLE_CHANNEL0, BOARD_VEHICLE_CHANNEL1},
    .a = {BOARD_VEHICLE_A0_PORT, BOARD_VEHICLE_A1_PORT},
    .b = {BOARD_VEHICLE_B0_PORT, BOARD_VEHICLE_B1_PORT},
    .ap = {BOARD_VEHICLE_A0_PIN, BOARD_VEHICLE_A1_PIN},
    .bp = {BOARD_VEHICLE_B0_PIN, BOARD_VEHICLE_B1_PIN},
    .verified = BOARD_VEHICLE_PWM_VERIFIED, .count = 2
};
static bool configured(const struct bridge *b)
{
    if (!b->verified || !b->timer || !b->timer->Instance) return false;
    if (b->count == 2 && (b->channel[0] == b->channel[1] ||
                          b->timer == grinding_bridge.timer)) return false;
    for (uint8_t i = 0; i < b->count; ++i) {
        if (b->channel[i] != TIM_CHANNEL_1 && b->channel[i] != TIM_CHANNEL_2 &&
            b->channel[i] != TIM_CHANNEL_3 && b->channel[i] != TIM_CHANNEL_4) return false;
        if (!b->a[i] || !b->b[i] || !b->ap[i] || !b->bp[i]) return false;
        /* 同一引脚当 A/B 会让 direction_write 的“先断后通”失效
         * （RESET 之后又 SET 同一个脚）。宏配错时直接判未配置。 */
        if (b->a[i] == b->b[i] && b->ap[i] == b->bp[i]) return false;
    }
    return true;
}
static void duty_write(struct bridge *b, uint16_t duty)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(b->timer) + 1U;
    /* Hold update events while staging both CCR preloads. The next update
     * applies the same duty to both outputs, on the same timer boundary. */
    uint32_t update_disabled = b->timer->Instance->CR1 & TIM_CR1_UDIS;
    b->timer->Instance->CR1 |= TIM_CR1_UDIS;
    for (uint8_t i = 0; i < b->count; ++i)
        __HAL_TIM_SET_COMPARE(b->timer, b->channel[i], (period * duty) / 1000U);
    if (!update_disabled) b->timer->Instance->CR1 &= ~TIM_CR1_UDIS;
    /* Direction switching must not wait for the timer's CCR preload update. */
    if (duty == 0) b->timer->Instance->EGR = TIM_EGR_UG;
}
static void direction_write(struct bridge *b, uint8_t i, uint8_t direction)
{
    /* Break before make across separate GPIO ports. Never produce A=B=1. */
    HAL_GPIO_WritePin(b->a[i], b->ap[i], GPIO_PIN_RESET);
    HAL_GPIO_WritePin(b->b[i], b->bp[i], GPIO_PIN_RESET);
    if (direction == 1) HAL_GPIO_WritePin(b->a[i], b->ap[i], GPIO_PIN_SET);
    if (direction == 2) HAL_GPIO_WritePin(b->b[i], b->bp[i], GPIO_PIN_SET);
    b->direction[i] = direction;
}
static int start(struct bridge *b)
{
    if (!configured(b)) return MOTOR_ERR_NOT_CONFIGURED;
    if (!b->started) {
        duty_write(b, 0);
        for (uint8_t i = 0; i < b->count; ++i) {
            if (HAL_TIM_PWM_Start(b->timer, b->channel[i]) != HAL_OK) {
                duty_write(b, 0);
                for (uint8_t j = 0; j < i; ++j)
                    (void)HAL_TIM_PWM_Stop(b->timer, b->channel[j]);
                b->pending = false;
                return MOTOR_ERR_IO;
            }
        }
        b->started = true;
    }
    return MOTOR_OK;
}
static int safe(void *context, uint8_t channel)
{
    struct bridge *b = context;
    if (channel >= b->count || !configured(b)) return MOTOR_ERR_NOT_CONFIGURED;
    duty_write(b, 0);
    /* A fault/stop clears both PWM channels before changing any direction. */
    for (uint8_t i = 0; i < b->count; ++i) direction_write(b, i, 0);
    b->pending = false;
    return MOTOR_OK;
}
static int drive(void *context, uint8_t channel, uint8_t direction, uint16_t duty)
{
    struct bridge *b = context;
    if (channel >= b->count || direction < 1 || direction > 2 || duty > 1000)
        return MOTOR_ERR_RANGE;
    int result = start(b);
    if (result != MOTOR_OK) return result;
    /* Stage channel A; commit both directions before raising either PWM. */
    if (b->count == 2 && channel == 0) {
        b->pending_direction = direction;
        b->pending_duty = duty;
        b->pending = true;
        return MOTOR_OK;
    }
    if (b->count == 2) {
        /* 只要求两通道属于同一批：duty 必须一致（同一次 apply_both 调用）。
         *
         * 不强制两通道物理方向相反。invert_direction 的语义是“该通道电气
         * 反装”的纠偏配置，不是“必须反装”；两个电机同向安装是合法的。
         * 原先要求 pending_direction != direction，一旦把两个通道的 INVERT
         * 配成相同值，vehicle 会立刻返回 INVALID 并整体进 fault。 */
        if (!b->pending || b->pending_duty != duty) return MOTOR_ERR_INVALID;
        if (b->direction[0] != b->pending_direction || b->direction[1] != direction) {
            duty_write(b, 0);
            direction_write(b, 0, b->pending_direction);
            direction_write(b, 1, direction);
        }
        b->pending = false;
    } else if (b->direction[0] != direction) {
        duty_write(b, 0);
        direction_write(b, 0, direction);
    }
    duty_write(b, duty);
    return MOTOR_OK;
}
static int grinding_output(void *context, enum dc_motor_output_mode mode, uint16_t duty)
{
    if (mode == DC_MOTOR_OUTPUT_COAST) return MOTOR_ERR_NOT_IMPLEMENTED;
    if (mode == DC_MOTOR_OUTPUT_BRAKE) return safe(context, 0);
    return drive(context, 0, mode == DC_MOTOR_OUTPUT_FORWARD ? 1 : 2, duty);
}
static uint32_t now(void *context) { (void)context; return HAL_GetTick(); }
static void lock(void *context) { (void)xSemaphoreTake(((struct bridge *)context)->mutex, portMAX_DELAY); }
static void unlock(void *context) { (void)xSemaphoreGive(((struct bridge *)context)->mutex); }
void board_pwm_controls_init(uint32_t now_ms)
{
    struct dc_motor_config dc = {0};
    struct vehicle_drive_config v = {0};
    grinding_bridge.mutex = xSemaphoreCreateMutex();
    dc.context = &grinding_bridge;
    dc.configured = configured(&grinding_bridge) && grinding_bridge.mutex != NULL;
    if (dc.configured) { dc.lock = lock; dc.unlock = unlock; }
    dc.now_ms = now;
    dc.direction_guard_ms = BOARD_DIRECTION_GUARD_MS;
    dc.apply_output = grinding_output;
    (void)dc_motor_init(&grinder, &dc);
    v.context = &vehicle_bridge;
    v.configured = configured(&vehicle_bridge);
    v.direction_guard_ms = BOARD_DIRECTION_GUARD_MS;
    v.channel[0].invert_direction = BOARD_VEHICLE_INVERT_A;
    v.channel[1].invert_direction = BOARD_VEHICLE_INVERT_B;
    v.apply = drive; v.brake = safe; v.safe = safe;
    (void)vehicle_drive_init(&vehicle, &v, now_ms);
}
struct dc_motor *board_pwm_grinder(void) { return &grinder; }
struct vehicle_drive *board_pwm_vehicle(void) { return &vehicle; }
