#ifndef DC_MOTOR_H
#define DC_MOTOR_H
#include <stdbool.h>
#include <stdint.h>
#include "motor_base.h"
#define DC_MOTOR_VALID_TARGET (UINT16_C(1) << 0)
#define DC_MOTOR_VALID_VOLTAGE (UINT16_C(1) << 2)
#define DC_MOTOR_VALID_FAULT (UINT16_C(1) << 3)
#define DC_MOTOR_STATE_ENABLED (UINT16_C(1) << 0)
#define DC_MOTOR_STATE_OUTPUT_ACTIVE (UINT16_C(1) << 1)
#define DC_MOTOR_STATE_STOP_REQUESTED (UINT16_C(1) << 2)
#define DC_MOTOR_STATE_FAULT (UINT16_C(1) << 3)
#define DC_MOTOR_STATE_WATCHDOG (UINT16_C(1) << 4)
#define DC_MOTOR_STATE_MASK UINT16_C(0x001f)
enum dc_motor_output_mode {
    DC_MOTOR_OUTPUT_COAST = 0,
    DC_MOTOR_OUTPUT_FORWARD = 1,
    DC_MOTOR_OUTPUT_REVERSE = 2,
    DC_MOTOR_OUTPUT_BRAKE = 3
};
#define DC_MOTOR_MAX_DUTY_PERMILLE UINT16_C(1000)
struct dc_motor_snapshot {
    uint16_t result, valid_fields, state_valid, state_flags;
    uint32_t target_rpm, voltage_mV, fault_code;
    uint8_t output_mode;
    uint16_t applied_duty_permille;
};
typedef int (*dc_motor_apply_fn)(void *, uint32_t, bool);
typedef int (*dc_motor_apply_output_fn)(void *, enum dc_motor_output_mode,
                                        uint16_t);
typedef int (*dc_motor_read_fn)(void *, uint32_t *);
typedef void (*dc_motor_lock_fn)(void *);
struct dc_motor_config {
    bool configured;
    uint32_t max_rpm;
    void *context;
    dc_motor_apply_fn apply;
    dc_motor_apply_output_fn apply_output;
    dc_motor_read_fn read_voltage, read_fault;
    dc_motor_lock_fn lock, unlock;
    uint32_t (*now_ms)(void *);
    uint32_t direction_guard_ms;
};
struct dc_motor {
    struct dc_motor_config config;
    bool initialized, target_valid, enabled, authorized, stop_requested;
    bool watchdog_latched, output_known, output_active, fault;
    uint32_t target_rpm, generation;
    enum dc_motor_output_mode output_mode;
    uint16_t applied_duty_permille;
    enum dc_motor_output_mode last_drive_mode;
    uint32_t brake_since_ms;
    /* 反向请求挂起：收到反向命令时先刹车，等 guard 时间到由
     * dc_motor_update() 执行真正的反向输出。 */
    bool pending_valid;
    enum dc_motor_output_mode pending_mode;
    uint16_t pending_duty_permille;
    int last_result;
};
int dc_motor_init(struct dc_motor *, const struct dc_motor_config *);
int dc_motor_set_velocity(struct dc_motor *, int32_t);
int dc_motor_set_output(struct dc_motor *, enum dc_motor_output_mode, uint16_t);
/* 周期性推进挂起的反向请求。需在 1~10 ms 周期任务里调用。 */
int dc_motor_update(struct dc_motor *, uint32_t now_ms);
int dc_motor_enable(struct dc_motor *);
int dc_motor_stop(struct dc_motor *);
int dc_motor_disable(struct dc_motor *);
int dc_motor_latch_watchdog(struct dc_motor *);
void dc_motor_clear_watchdog(struct dc_motor *);
uint32_t dc_motor_generation(struct dc_motor *);
int dc_motor_get_snapshot(struct dc_motor *, struct dc_motor_snapshot *);
#endif
