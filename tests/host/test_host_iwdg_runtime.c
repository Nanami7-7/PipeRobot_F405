#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>

#include "host_iwdg_runtime.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct callback_fixture {
    int refresh_calls;
    int refresh_result;
    int reset_calls;
    int reset_result;
    enum host_reset_cause reset_cause;
    uint32_t reset_flags;
    uint32_t cleared_reset_flags;
    int read_flags_result;
    int clear_flags_result;
    int motion_disable_calls;
    int motion_disable_result;
    int checkpoint_calls;
    int checkpoint_result;
    bool checkpoint_valid;
    bool checkpoint_light_on;
    int light_calls;
    bool light_on;
};

static int refresh_callback(void *context)
{
    struct callback_fixture *fixture = context;

    fixture->refresh_calls++;
    return fixture->refresh_result;
}

static int reset_cause_callback(void *context, enum host_reset_cause *cause)
{
    struct callback_fixture *fixture = context;

    fixture->reset_calls++;
    if (fixture->reset_result != 0) {
        return fixture->reset_result;
    }
    *cause = fixture->reset_cause;
    return 0;
}

static void fixture_init(struct callback_fixture *fixture)
{
    fixture->refresh_calls = 0;
    fixture->refresh_result = 0;
    fixture->reset_calls = 0;
    fixture->reset_result = 0;
    fixture->reset_cause = HOST_RESET_CAUSE_UNKNOWN;
    fixture->reset_flags = 0U;
    fixture->cleared_reset_flags = 0U;
    fixture->read_flags_result = 0;
    fixture->clear_flags_result = 0;
    fixture->motion_disable_calls = 0;
    fixture->motion_disable_result = 0;
    fixture->checkpoint_calls = 0;
    fixture->checkpoint_result = 0;
    fixture->checkpoint_valid = false;
    fixture->checkpoint_light_on = false;
    fixture->light_calls = 0;
    fixture->light_on = false;
}

static int runtime_init(struct host_iwdg_runtime *runtime,
                        struct callback_fixture *fixture)
{
    return host_iwdg_runtime_init(runtime, 100U, 50U,
                                   refresh_callback,
                                   reset_cause_callback,
                                   fixture);
}

static int mark_all_components(struct host_iwdg_runtime *runtime,
                               uint32_t now_ms)
{
    CHECK(host_iwdg_runtime_mark_progress(
              runtime, HOST_HEALTH_COMPONENT_HOST_SERVICE, now_ms) == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              runtime, HOST_HEALTH_COMPONENT_MOTOR_TASK, now_ms) == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              runtime, HOST_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE, now_ms) == 0);
    return 0;
}

static int test_init_injects_reset_cause_and_keeps_motion_locked(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    fixture.reset_cause = HOST_RESET_CAUSE_IWDG;
    CHECK(runtime_init(&runtime, &fixture) == 0);
    CHECK(fixture.reset_calls == 1);
    CHECK(host_iwdg_runtime_reset_cause(&runtime) == HOST_RESET_CAUSE_IWDG);
    CHECK(!host_iwdg_runtime_is_expired(&runtime));
    CHECK(host_iwdg_runtime_motion_restore_forbidden(&runtime));
    return 0;
}

static int test_refresh_requires_all_health_components(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    CHECK(runtime_init(&runtime, &fixture) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 101U) == HOST_IWDG_RUNTIME_WAIT);
    CHECK(fixture.refresh_calls == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              &runtime, HOST_HEALTH_COMPONENT_HOST_SERVICE, 102U) == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              &runtime, HOST_HEALTH_COMPONENT_MOTOR_TASK, 103U) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 104U) == HOST_IWDG_RUNTIME_WAIT);
    CHECK(fixture.refresh_calls == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              &runtime, HOST_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE, 105U) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 106U) ==
          HOST_IWDG_RUNTIME_REFRESHED);
    CHECK(fixture.refresh_calls == 1);
    CHECK(host_iwdg_runtime_poll(&runtime, 107U) == HOST_IWDG_RUNTIME_WAIT);
    CHECK(fixture.refresh_calls == 1);
    return 0;
}

static int test_refresh_failure_latches_expired_and_blocks_future_refresh(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    fixture.refresh_result = -17;
    CHECK(runtime_init(&runtime, &fixture) == 0);
    CHECK(mark_all_components(&runtime, 102U) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 103U) ==
          HOST_IWDG_RUNTIME_EXPIRED);
    CHECK(fixture.refresh_calls == 1);
    CHECK(runtime.last_refresh_error == -17);
    CHECK(host_iwdg_runtime_is_expired(&runtime));
    CHECK(host_iwdg_runtime_motion_restore_forbidden(&runtime));

    CHECK(mark_all_components(&runtime, 104U) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 105U) ==
          HOST_IWDG_RUNTIME_EXPIRED);
    CHECK(fixture.refresh_calls == 1);
    return 0;
}

static int test_policy_expiry_does_not_call_refresh(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    CHECK(runtime_init(&runtime, &fixture) == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              &runtime, HOST_HEALTH_COMPONENT_HOST_SERVICE, 101U) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 150U) == HOST_IWDG_RUNTIME_WAIT);
    CHECK(host_iwdg_runtime_poll(&runtime, 151U) ==
          HOST_IWDG_RUNTIME_EXPIRED);
    CHECK(fixture.refresh_calls == 0);
    CHECK(host_iwdg_runtime_is_expired(&runtime));
    return 0;
}

static int test_reset_cause_failure_prevents_initialization(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    fixture.reset_result = -23;
    CHECK(host_iwdg_runtime_init(&runtime, 0U, 50U,
                                 refresh_callback,
                                 reset_cause_callback,
                                 &fixture) ==
          HOST_IWDG_RUNTIME_ERR_RESET_CAUSE);
    CHECK(fixture.reset_calls == 1);
    CHECK(!runtime.initialized);
    CHECK(host_iwdg_runtime_poll(&runtime, 1U) ==
          HOST_IWDG_RUNTIME_ERR_NOT_INITIALIZED);
    CHECK(host_iwdg_runtime_motion_restore_forbidden(&runtime));
    return 0;
}

static int test_invalid_initialization_arguments(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    CHECK(host_iwdg_runtime_init(NULL, 0U, 50U,
                                 refresh_callback,
                                 reset_cause_callback,
                                 &fixture) ==
          HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT);
    CHECK(host_iwdg_runtime_init(&runtime, 0U, 0U,
                                 refresh_callback,
                                 reset_cause_callback,
                                 &fixture) ==
          HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT);
    CHECK(host_iwdg_runtime_init(&runtime, 0U, 50U,
                                 NULL,
                                 reset_cause_callback,
                                 &fixture) ==
          HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT);
    CHECK(host_iwdg_runtime_init(&runtime, 0U, 50U,
                                 refresh_callback,
                                 NULL,
                                 &fixture) ==
          HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT);
    return 0;
}


static int reset_flags_read_callback(void *context, uint32_t *flags)
{
    struct callback_fixture *fixture = context;

    if (fixture->read_flags_result != 0) {
        return fixture->read_flags_result;
    }
    *flags = fixture->reset_flags;
    return 0;
}

static int reset_flags_clear_callback(void *context, uint32_t flags)
{
    struct callback_fixture *fixture = context;

    fixture->cleared_reset_flags = flags;
    return fixture->clear_flags_result;
}

static int motion_disable_callback(void *context)
{
    struct callback_fixture *fixture = context;

    fixture->motion_disable_calls++;
    return fixture->motion_disable_result;
}

static int checkpoint_callback(void *context,
                               bool *valid,
                               bool *camera_light_on)
{
    struct callback_fixture *fixture = context;

    fixture->checkpoint_calls++;
    if (fixture->checkpoint_result != 0) {
        return fixture->checkpoint_result;
    }
    *valid = fixture->checkpoint_valid;
    *camera_light_on = fixture->checkpoint_light_on;
    return 0;
}

static int camera_light_callback(void *context, bool enabled)
{
    struct callback_fixture *fixture = context;

    fixture->light_calls++;
    fixture->light_on = enabled;
    return 0;
}

static int test_reset_capture_decodes_and_clears_all_causes(void)
{
    static const struct {
        uint32_t flag;
        enum host_reset_cause cause;
    } cases[] = {
        { HOST_RESET_FLAG_IWDG, HOST_RESET_CAUSE_IWDG },
        { HOST_RESET_FLAG_WWDG, HOST_RESET_CAUSE_WWDG },
        { HOST_RESET_FLAG_BOR, HOST_RESET_CAUSE_BROWN_OUT },
        { HOST_RESET_FLAG_POR, HOST_RESET_CAUSE_POWER_ON },
        { HOST_RESET_FLAG_EXTERNAL, HOST_RESET_CAUSE_EXTERNAL },
        { HOST_RESET_FLAG_SOFTWARE, HOST_RESET_CAUSE_SOFTWARE }
    };
    size_t index;

    for (index = 0U; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        struct callback_fixture fixture;
        struct host_reset_capture capture;
        struct host_reset_capture_io io;

        fixture_init(&fixture);
        fixture.reset_flags = cases[index].flag;
        io.read_flags = reset_flags_read_callback;
        io.clear_flags = reset_flags_clear_callback;
        io.context = &fixture;
        CHECK(host_reset_capture_init(&capture, &io) == HOST_RESET_CAPTURE_OK);
        CHECK(host_reset_capture_capture(&capture) == HOST_RESET_CAPTURE_OK);
        CHECK(capture.raw_flags == cases[index].flag);
        CHECK(capture.recognized_flags == cases[index].flag);
        CHECK(capture.cause == cases[index].cause);
        CHECK(fixture.cleared_reset_flags == cases[index].flag);
        CHECK(capture.cleared);
    }
    return 0;
}

static int test_reset_capture_preserves_cause_when_clear_fails(void)
{
    struct callback_fixture fixture;
    struct host_reset_capture capture;
    struct host_reset_capture_io io;

    fixture_init(&fixture);
    fixture.reset_flags = HOST_RESET_FLAG_IWDG | HOST_RESET_FLAG_BOR;
    fixture.clear_flags_result = -31;
    io.read_flags = reset_flags_read_callback;
    io.clear_flags = reset_flags_clear_callback;
    io.context = &fixture;
    CHECK(host_reset_capture_init(&capture, &io) == HOST_RESET_CAPTURE_OK);
    CHECK(host_reset_capture_capture(&capture) ==
          HOST_RESET_CAPTURE_ERR_CLEAR);
    CHECK(capture.cause == HOST_RESET_CAUSE_IWDG);
    CHECK(capture.raw_flags == fixture.reset_flags);
    CHECK(!capture.cleared);
    CHECK(capture.clear_result == -31);
    return 0;
}

static int test_startup_safety_disables_motion_and_restores_checkpoint_light(void)
{
    struct callback_fixture fixture;
    struct host_reset_capture capture;
    struct host_reset_capture_io io;
    struct host_iwdg_startup_callbacks startup;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    fixture.reset_flags = HOST_RESET_FLAG_IWDG;
    fixture.checkpoint_valid = true;
    fixture.checkpoint_light_on = true;
    io.read_flags = reset_flags_read_callback;
    io.clear_flags = reset_flags_clear_callback;
    io.context = &fixture;
    startup.disable_motion = motion_disable_callback;
    startup.read_checkpoint = checkpoint_callback;
    startup.set_camera_light = camera_light_callback;
    CHECK(host_reset_capture_init(&capture, &io) == HOST_RESET_CAPTURE_OK);
    CHECK(host_iwdg_runtime_init_with_reset_capture(
              &runtime, 100U, 50U, refresh_callback, &fixture, &capture,
              &startup, &fixture) == 0);
    CHECK(fixture.motion_disable_calls == 1);
    CHECK(fixture.light_calls == 1);
    CHECK(fixture.light_on);
    CHECK(runtime.startup.motion_outputs_disabled);
    CHECK(runtime.startup.checkpoint_valid);
    CHECK(runtime.startup.camera_light_restored);
    CHECK(host_iwdg_runtime_reset_cause(&runtime) == HOST_RESET_CAUSE_IWDG);
    CHECK(host_iwdg_runtime_reset_flags(&runtime) == HOST_RESET_FLAG_IWDG);
    CHECK(host_iwdg_runtime_reset_flags_cleared(&runtime));
    CHECK(host_iwdg_runtime_motion_restore_forbidden(&runtime));
    return 0;
}


static int test_reset_capture_read_failure_is_injected(void)
{
    struct callback_fixture fixture;
    struct host_reset_capture capture;
    struct host_reset_capture_io io;

    fixture_init(&fixture);
    fixture.read_flags_result = -29;
    io.read_flags = reset_flags_read_callback;
    io.clear_flags = reset_flags_clear_callback;
    io.context = &fixture;
    CHECK(host_reset_capture_init(&capture, &io) == HOST_RESET_CAPTURE_OK);
    CHECK(host_reset_capture_capture(&capture) == HOST_RESET_CAPTURE_ERR_READ);
    CHECK(capture.read_result == -29);
    CHECK(!capture.captured);
    CHECK(fixture.cleared_reset_flags == 0U);
    return 0;
}

static int test_checkpoint_read_failure_forces_light_off(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_startup_callbacks startup;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    fixture.checkpoint_result = -37;
    startup.disable_motion = motion_disable_callback;
    startup.read_checkpoint = checkpoint_callback;
    startup.set_camera_light = camera_light_callback;
    CHECK(host_iwdg_runtime_init_with_startup(
              &runtime, 100U, 50U, refresh_callback,
              reset_cause_callback, &fixture, &startup) == 0);
    CHECK(fixture.motion_disable_calls == 1);
    CHECK(fixture.checkpoint_calls == 1);
    CHECK(fixture.light_calls == 1);
    CHECK(!fixture.light_on);
    CHECK(runtime.startup.checkpoint_error == -37);
    CHECK(!runtime.startup.checkpoint_valid);
    CHECK(runtime.startup.camera_light_restored);
    CHECK(!host_iwdg_runtime_is_expired(&runtime));
    return 0;
}

static int test_flash_failure_is_degraded_but_does_not_block_feed(void)
{
    struct callback_fixture fixture;
    struct host_iwdg_runtime runtime;

    fixture_init(&fixture);
    CHECK(runtime_init(&runtime, &fixture) == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              &runtime, HOST_HEALTH_COMPONENT_HOST_SERVICE, 102U) == 0);
    CHECK(host_iwdg_runtime_mark_progress(
              &runtime, HOST_HEALTH_COMPONENT_MOTOR_TASK, 102U) == 0);
    CHECK(host_iwdg_runtime_report_diagnostic_storage_result(
              &runtime, -44, 102U) == 0);
    CHECK(host_iwdg_runtime_poll(&runtime, 103U) ==
          HOST_IWDG_RUNTIME_REFRESHED);
    CHECK(fixture.refresh_calls == 1);
    CHECK(runtime.diagnostic_storage_degraded);
    CHECK(runtime.last_diagnostic_storage_error == -44);
    CHECK(runtime.diagnostic_storage_error_count == 1U);
    return 0;
}

int main(void)
{
    CHECK(test_init_injects_reset_cause_and_keeps_motion_locked() == 0);
    CHECK(test_refresh_requires_all_health_components() == 0);
    CHECK(test_refresh_failure_latches_expired_and_blocks_future_refresh() == 0);
    CHECK(test_policy_expiry_does_not_call_refresh() == 0);
    CHECK(test_reset_cause_failure_prevents_initialization() == 0);
    CHECK(test_invalid_initialization_arguments() == 0);
    CHECK(test_reset_capture_decodes_and_clears_all_causes() == 0);
    CHECK(test_reset_capture_preserves_cause_when_clear_fails() == 0);
    CHECK(test_reset_capture_read_failure_is_injected() == 0);
    CHECK(test_startup_safety_disables_motion_and_restores_checkpoint_light() == 0);
    CHECK(test_checkpoint_read_failure_forces_light_off() == 0);
    CHECK(test_flash_failure_is_degraded_but_does_not_block_feed() == 0);
    puts("host_iwdg_runtime tests passed");
    return 0;
}