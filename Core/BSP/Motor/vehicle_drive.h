#ifndef VEHICLE_DRIVE_H
#define VEHICLE_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "motor_base.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VEHICLE_DRIVE_MAX_DUTY_PERMILLE UINT16_C(1000)
#define VEHICLE_DRIVE_RAMP_FULL_SCALE_MS UINT32_C(1000)
#define VEHICLE_DRIVE_STATE_FORWARD UINT8_C(1)
#define VEHICLE_DRIVE_STATE_REVERSE UINT8_C(2)
#define VEHICLE_DRIVE_CHANNEL_A UINT8_C(0)
#define VEHICLE_DRIVE_CHANNEL_B UINT8_C(1)

enum vehicle_drive_output_state {
    VEHICLE_DRIVE_OUTPUT_SAFE = 0,
    VEHICLE_DRIVE_OUTPUT_DRIVE = 1,
    VEHICLE_DRIVE_OUTPUT_BRAKE = 2,
    VEHICLE_DRIVE_OUTPUT_UNKNOWN = 3
};

struct vehicle_drive_channel_config {
    /* true means this board channel's electrical direction is inverted. */
    bool invert_direction;
};

typedef int (*vehicle_drive_apply_fn)(void *context, uint8_t channel,
                                      uint8_t physical_direction,
                                      uint16_t duty_permille);
typedef int (*vehicle_drive_brake_fn)(void *context, uint8_t channel);
typedef int (*vehicle_drive_safe_fn)(void *context, uint8_t channel);

struct vehicle_drive_config {
    bool configured;
    uint32_t direction_guard_ms;
    struct vehicle_drive_channel_config channel[2];
    void *context;
    vehicle_drive_apply_fn apply;
    vehicle_drive_brake_fn brake;
    vehicle_drive_safe_fn safe;
};

struct vehicle_drive_snapshot {
    uint16_t target_duty_permille;
    uint16_t applied_duty_permille;
    uint8_t target_direction;
    uint8_t direction;
    uint8_t output_state;
    bool fault;
    bool watchdog_latched;
};

struct vehicle_drive {
    struct vehicle_drive_config config;
    bool initialized;
    bool fault;
    bool watchdog_latched;
    bool transition_pending;
    bool safety_inhibited;
    uint8_t target_direction;
    uint8_t direction;
    uint8_t output_state;
    uint16_t target_duty_permille;
    uint16_t applied_duty_permille;
    uint32_t last_update_ms;
    uint32_t transition_at_ms;
    uint32_t safety_generation;
    int last_result;
};

int vehicle_drive_init(struct vehicle_drive *drive,
                       const struct vehicle_drive_config *config,
                       uint32_t now_ms);
int vehicle_drive_set_target(struct vehicle_drive *drive, uint8_t direction,
                             uint16_t duty_permille, uint32_t now_ms);
int vehicle_drive_stop(struct vehicle_drive *drive, uint32_t now_ms);
int vehicle_drive_update(struct vehicle_drive *drive, uint32_t now_ms);
int vehicle_drive_brake_now(struct vehicle_drive *drive, uint32_t now_ms);
int vehicle_drive_latch_watchdog(struct vehicle_drive *drive,
                                 uint32_t now_ms);
int vehicle_drive_clear_fault(struct vehicle_drive *drive);
int vehicle_drive_get_snapshot(const struct vehicle_drive *drive,
                               struct vehicle_drive_snapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif
