#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "vehicle_drive.h"

struct fixture {
    uint8_t direction[2];
    uint16_t duty[2];
    uint8_t state[2];
    int fail_channel;
    unsigned safe_calls[2];
    bool fail_safe;
};

static int apply(void *context, uint8_t channel, uint8_t direction,
                 uint16_t duty)
{
    struct fixture *f = context;
    if ((int)channel == f->fail_channel) return MOTOR_ERR_IO;
    f->direction[channel] = direction;
    f->duty[channel] = duty;
    f->state[channel] = 1U;
    return MOTOR_OK;
}

static int brake(void *context, uint8_t channel)
{
    struct fixture *f = context;
    f->duty[channel] = 0U;
    f->state[channel] = 2U;
    return MOTOR_OK;
}

static int safe(void *context, uint8_t channel)
{
    struct fixture *f = context;
    ++f->safe_calls[channel];
    if (f->fail_safe) return MOTOR_ERR_IO;
    f->duty[channel] = 0U;
    f->state[channel] = 0U;
    return MOTOR_OK;
}

static void setup(struct vehicle_drive *drive, struct fixture *fixture,
                  uint32_t guard_ms)
{
    struct vehicle_drive_config config = {0};
    config.configured = true;
    config.direction_guard_ms = guard_ms;
    config.channel[VEHICLE_DRIVE_CHANNEL_B].invert_direction = true;
    config.context = fixture;
    config.apply = apply;
    config.brake = brake;
    config.safe = safe;
    fixture->fail_channel = -1;
    assert(vehicle_drive_init(drive, &config, 0U) == MOTOR_OK);
}

static void test_linked_outputs_and_ramp(void)
{
    struct vehicle_drive drive = {0};
    struct fixture fixture = {0};
    struct vehicle_drive_snapshot snapshot;

    setup(&drive, &fixture, 30U);
    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_FORWARD,
                                    1000U, 0U) == MOTOR_OK);
    assert(vehicle_drive_update(&drive, 500U) == MOTOR_OK);
    assert(fixture.duty[0] == 500U && fixture.duty[1] == 500U);
    assert(fixture.direction[0] == VEHICLE_DRIVE_STATE_FORWARD);
    assert(fixture.direction[1] == VEHICLE_DRIVE_STATE_REVERSE);
    assert(vehicle_drive_update(&drive, 1000U) == MOTOR_OK);
    assert(vehicle_drive_get_snapshot(&drive, &snapshot) == MOTOR_OK);
    assert(snapshot.applied_duty_permille == 1000U);

    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_REVERSE,
                                    800U, 1000U) == MOTOR_OK);
    assert(vehicle_drive_update(&drive, 1500U) == MOTOR_OK);
    assert(fixture.state[0] == 1U && fixture.duty[0] == 500U);
    assert(fixture.duty[0] == fixture.duty[1]);
    assert(vehicle_drive_update(&drive, 2000U) == MOTOR_OK);
    assert(fixture.state[0] == 2U && fixture.state[1] == 2U);
    assert(vehicle_drive_update(&drive, 2029U) == MOTOR_OK);
    assert(vehicle_drive_get_snapshot(&drive, &snapshot) == MOTOR_OK);
    assert(snapshot.direction == VEHICLE_DRIVE_STATE_FORWARD);
    assert(vehicle_drive_update(&drive, 2030U) == MOTOR_OK);
    assert(vehicle_drive_update(&drive, 2530U) == MOTOR_OK);
    assert(fixture.duty[0] == 500U && fixture.duty[1] == 500U);
    assert(fixture.direction[0] == VEHICLE_DRIVE_STATE_REVERSE);
    assert(fixture.direction[1] == VEHICLE_DRIVE_STATE_FORWARD);
}

static void test_stop_watchdog_and_fault(void)
{
    struct vehicle_drive drive = {0};
    struct fixture fixture = {0};
    struct vehicle_drive_snapshot snapshot;

    setup(&drive, &fixture, 0U);
    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_FORWARD,
                                    1000U, 0U) == MOTOR_OK);
    assert(vehicle_drive_update(&drive, 1000U) == MOTOR_OK);
    assert(vehicle_drive_stop(&drive, 1500U) == MOTOR_OK);
    assert(fixture.duty[0] == 1000U && fixture.duty[1] == 1000U);
    assert(vehicle_drive_update(&drive, 2000U) == MOTOR_OK);
    assert(fixture.duty[0] == 500U && fixture.duty[1] == 500U);
    assert(vehicle_drive_update(&drive, 2500U) == MOTOR_OK);
    assert(fixture.state[0] == 2U && fixture.state[1] == 2U);
    assert(vehicle_drive_latch_watchdog(&drive, 2501U) == MOTOR_OK);
    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_FORWARD,
                                    1U, 2502U) == MOTOR_ERR_BUSY);
    assert(vehicle_drive_get_snapshot(&drive, &snapshot) == MOTOR_OK);
    assert(snapshot.watchdog_latched && snapshot.applied_duty_permille == 0U);
    assert(vehicle_drive_clear_fault(&drive) == MOTOR_OK);

    fixture.fail_channel = 1;
    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_FORWARD,
                                    1000U, 3000U) == MOTOR_OK);
    assert(vehicle_drive_update(&drive, 3100U) == MOTOR_ERR_IO);
    assert(vehicle_drive_get_snapshot(&drive, &snapshot) == MOTOR_OK);
    assert(snapshot.fault && snapshot.applied_duty_permille == 0U);
    assert(fixture.state[0] == 0U && fixture.state[1] == 0U);
}

static void test_unconfigured_and_range(void)
{
    struct vehicle_drive drive = {0};
    struct vehicle_drive_config config = {0};
    struct fixture fixture = {0};
    setup(&drive, &fixture, 0U);
    assert(vehicle_drive_set_target(&drive, 0U, 0U, 0U) == MOTOR_ERR_RANGE);
    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_FORWARD,
                                    1001U, 0U) == MOTOR_ERR_RANGE);
    assert(vehicle_drive_init(&drive, &config, 0U) == MOTOR_OK);
    assert(vehicle_drive_set_target(&drive, VEHICLE_DRIVE_STATE_FORWARD,
                                    1U, 0U) == MOTOR_ERR_NOT_CONFIGURED);
}

static void test_guard_idle_wrap_and_failed_safe(void)
{
    struct vehicle_drive d = {0};
    struct fixture f = {0};
    setup(&d, &f, 100);
    /* Idle time cannot be consumed by a newly accepted target. */
    assert(vehicle_drive_set_target(&d, 1, 1000, UINT32_MAX - 99) == MOTOR_OK);
    assert(vehicle_drive_update(&d, 0) == MOTOR_OK);
    assert(d.applied_duty_permille == 100);
    assert(vehicle_drive_stop(&d, 0) == MOTOR_OK);
    assert(vehicle_drive_update(&d, 100) == MOTOR_OK);
    assert(d.output_state == VEHICLE_DRIVE_OUTPUT_BRAKE);
    assert(vehicle_drive_set_target(&d, 2, 100, 101) == MOTOR_OK);
    assert(vehicle_drive_update(&d, 199) == MOTOR_OK);
    assert(d.direction == 1 && d.applied_duty_permille == 0);
    assert(vehicle_drive_update(&d, 200) == MOTOR_OK);
    assert(d.direction == 2 && d.applied_duty_permille == 0);
    assert(vehicle_drive_update(&d, 300) == MOTOR_OK);
    assert(d.applied_duty_permille == 100);
    f.fail_safe = true;
    f.fail_channel = 1;
    unsigned a = f.safe_calls[0], b = f.safe_calls[1];
    assert(vehicle_drive_set_target(&d, 2, 200, 300) == MOTOR_OK);
    assert(vehicle_drive_update(&d, 400) == MOTOR_ERR_IO);
    assert(f.safe_calls[0] == a + 1 && f.safe_calls[1] == b + 1);
    assert(d.fault && d.output_state == VEHICLE_DRIVE_OUTPUT_UNKNOWN);
    assert(d.applied_duty_permille == 100);
    assert(vehicle_drive_clear_fault(&d) == MOTOR_ERR_IO);
    f.fail_safe = false;
    assert(vehicle_drive_clear_fault(&d) == MOTOR_OK);
    assert(d.target_duty_permille == 0 && d.applied_duty_permille == 0);
    /* Reinitialization with the object's config must still attempt safe IO. */
    a = f.safe_calls[0];
    assert(vehicle_drive_init(&d, &d.config, 500) == MOTOR_OK);
    assert(f.safe_calls[0] == a + 1);
    d.safety_inhibited = true;
    assert(vehicle_drive_clear_fault(&d) == MOTOR_ERR_BUSY);
}

int main(void)
{
    test_guard_idle_wrap_and_failed_safe();
    test_linked_outputs_and_ramp();
    test_stop_watchdog_and_fault();
    test_unconfigured_and_range();
    puts("vehicle_drive: PASS");
    return 0;
}
