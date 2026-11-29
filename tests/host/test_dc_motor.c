#include "dc_motor.h"
#include "host_protocol.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>

#define CHECK(expression) do { \
    if (!(expression)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expression); \
        return 1; \
    } \
} while (0)

struct fake_output {
    unsigned lock_depth, locks, unlocks, violations;
    unsigned applies, output_applies, voltage_reads, fault_reads;
    bool expect_lock;
    uint32_t rpm, voltage, fault_code, now;
    bool enabled;
    enum dc_motor_output_mode output_mode;
    uint16_t duty_permille;
    int apply_result, voltage_result, fault_result;
    struct dc_motor *interrupt_motor;
    int interrupt_operation, interrupt_result;
};

enum { INTERRUPT_STOP = 1, INTERRUPT_DISABLE, INTERRUPT_WATCHDOG,
       INTERRUPT_SET_ZERO, INTERRUPT_FAULT_SNAPSHOT };

static void fake_lock(void *context)
{
    struct fake_output *fake = context;
    if (fake->lock_depth != 0U) ++fake->violations;
    ++fake->lock_depth;
    ++fake->locks;
}

static void fake_unlock(void *context)
{
    struct fake_output *fake = context;
    if (fake->lock_depth != 1U) ++fake->violations;
    --fake->lock_depth;
    ++fake->unlocks;
}

static int fake_apply(void *context, uint32_t rpm, bool enabled)
{
    struct fake_output *fake = context;
    if (fake->lock_depth != (fake->expect_lock ? 1U : 0U)) {
        ++fake->violations;
    }
    ++fake->applies;
    /* Even a failure may have modified hardware; the controller cannot assume
     * either the old output or the attempted output was actually committed. */
    fake->rpm = rpm;
    fake->enabled = enabled;
    return fake->apply_result;
}

static int fake_apply_output(void *context, enum dc_motor_output_mode mode,
                             uint16_t duty_permille)
{
    struct fake_output *fake = context;
    if (fake->lock_depth != (fake->expect_lock ? 1U : 0U)) {
        ++fake->violations;
    }
    ++fake->output_applies;
    fake->output_mode = mode;
    fake->duty_permille = duty_permille;
    return fake->apply_result;
}

static int fake_read_voltage(void *context, uint32_t *voltage)
{
    struct fake_output *fake = context;
    if (fake->lock_depth != 0U) ++fake->violations;
    ++fake->voltage_reads;
    *voltage = fake->voltage;
    return fake->voltage_result;
}

static int fake_read_fault(void *context, uint32_t *fault_code)
{
    struct fake_output *fake = context;
    struct dc_motor *interrupt_motor = fake->interrupt_motor;
    if (fake->lock_depth != 0U) ++fake->violations;
    ++fake->fault_reads;
    *fault_code = fake->fault_code;
    fake->interrupt_motor = NULL;
    if (interrupt_motor != NULL) {
        switch (fake->interrupt_operation) {
        case INTERRUPT_STOP:
            fake->interrupt_result = dc_motor_stop(interrupt_motor);
            break;
        case INTERRUPT_DISABLE:
            fake->interrupt_result = dc_motor_disable(interrupt_motor);
            break;
        case INTERRUPT_WATCHDOG:
            fake->interrupt_result = dc_motor_latch_watchdog(interrupt_motor);
            break;
        case INTERRUPT_FAULT_SNAPSHOT: {
            struct dc_motor_snapshot snapshot;
            fake->fault_code = 77U;
            fake->interrupt_result = dc_motor_get_snapshot(interrupt_motor,
                                                          &snapshot);
            break;
        }
        default:
            fake->interrupt_result = dc_motor_set_velocity(interrupt_motor, 0);
            break;
        }
    }
    return fake->fault_result;
}

static struct dc_motor_config fake_config(struct fake_output *fake)
{
    struct dc_motor_config config = {0};
    memset(fake, 0, sizeof(*fake));
    fake->expect_lock = true;
    fake->voltage = 24000U;
    config.configured = true;
    config.max_rpm = 3000U;
    config.context = fake;
    config.apply = fake_apply;
    config.read_voltage = fake_read_voltage;
    config.read_fault = fake_read_fault;
    config.lock = fake_lock;
    config.unlock = fake_unlock;
    return config;
}

static int balanced(const struct fake_output *fake)
{
    return fake->lock_depth == 0U && fake->locks == fake->unlocks &&
           fake->violations == 0U;
}

static int empty_snapshot(struct dc_motor *motor, int result,
                          uint16_t expected_protocol_result)
{
    struct dc_motor_snapshot snapshot;
    struct dc_motor_snapshot expected;
    memset(&snapshot, 0xa5, sizeof(snapshot));
    memset(&expected, 0, sizeof(expected));
    expected.result = expected_protocol_result;
    CHECK(dc_motor_get_snapshot(motor, &snapshot) == result);
    CHECK(memcmp(&snapshot, &expected, sizeof(snapshot)) == 0);
    return 0;
}

static int start_running(struct dc_motor *motor, struct fake_output *fake,
                         int32_t rpm)
{
    struct dc_motor_config config = fake_config(fake);
    CHECK(dc_motor_init(motor, &config) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(motor, rpm) == MOTOR_OK);
    CHECK(dc_motor_enable(motor) == MOTOR_OK);
    return 0;
}

static int test_masks_and_boot(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    struct dc_motor_snapshot snapshot;

    CHECK(DC_MOTOR_VALID_TARGET == 0x0001U);
    CHECK(DC_MOTOR_VALID_VOLTAGE == 0x0004U);
    CHECK(DC_MOTOR_VALID_FAULT == 0x0008U);
    CHECK(DC_MOTOR_STATE_MASK == 0x001fU);
    CHECK(DC_MOTOR_STATE_ENABLED == 0x0001U);
    CHECK(DC_MOTOR_STATE_OUTPUT_ACTIVE == 0x0002U);
    CHECK(DC_MOTOR_STATE_STOP_REQUESTED == 0x0004U);
    CHECK(DC_MOTOR_STATE_FAULT == 0x0008U);
    CHECK(DC_MOTOR_STATE_WATCHDOG == 0x0010U);
    CHECK(MOTOR_ERR_NOT_CONFIGURED == -11);
    memset(&motor, 0xa5, sizeof(motor));
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(fake.applies == 1U && fake.rpm == 0U && !fake.enabled);
    CHECK(fake.voltage_reads == 0U && fake.fault_reads == 0U);
    CHECK(!motor.target_valid && motor.target_rpm == 0U);
    CHECK(!motor.enabled && !motor.authorized);
    CHECK(motor.output_known && !motor.output_active);
    CHECK(motor.stop_requested && !motor.watchdog_latched);
    CHECK(dc_motor_generation(&motor) == 0U);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.result == HOST_PROTOCOL_RESULT_OK);
    CHECK(snapshot.valid_fields == (DC_MOTOR_VALID_VOLTAGE |
                                   DC_MOTOR_VALID_FAULT));
    CHECK(snapshot.target_rpm == 0U && snapshot.voltage_mV == 24000U);
    CHECK(snapshot.fault_code == 0U);
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    CHECK(snapshot.state_flags == DC_MOTOR_STATE_STOP_REQUESTED);
    CHECK((snapshot.valid_fields & 0x0002U) == 0U); /* No actual RPM. */
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_INVALID);
    CHECK(fake.applies == 1U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_INVALID,
                         HOST_PROTOCOL_RESULT_INVALID_PARAMETER) == 0);
    CHECK(dc_motor_set_velocity(&motor, 500) == MOTOR_OK);
    CHECK(fake.applies == 1U && !motor.authorized && !motor.enabled);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.target_rpm == 500U);
    CHECK(snapshot.valid_fields == 0x000dU);
    CHECK(snapshot.state_flags == DC_MOTOR_STATE_STOP_REQUESTED);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 2U && fake.rpm == 500U && fake.enabled);
    CHECK(motor.enabled && motor.authorized && !motor.stop_requested);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.state_flags == (DC_MOTOR_STATE_ENABLED |
                                   DC_MOTOR_STATE_OUTPUT_ACTIVE));
    CHECK(dc_motor_generation(&motor) == 0U);
    CHECK(balanced(&fake));
    return 0;
}

static uint32_t fake_now(void *context)
{
    return ((struct fake_output *)context)->now;
}

static int test_output_mode_control_and_boot(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    struct dc_motor_snapshot snapshot;
    config.apply = NULL;
    config.apply_output = fake_apply_output;
    config.max_rpm = 0U;
    config.now_ms = fake_now;

    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(fake.output_applies == 1U);
    CHECK(fake.output_mode == DC_MOTOR_OUTPUT_BRAKE && fake.duty_permille == 0U);
    CHECK(dc_motor_set_velocity(&motor, 0) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(dc_motor_set_velocity(&motor, 500) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(!motor.target_valid && fake.output_applies == 1U);
    CHECK(!motor.output_active && !motor.authorized);
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_FORWARD, 1000U) == MOTOR_OK);
    CHECK(motor.output_mode == DC_MOTOR_OUTPUT_FORWARD);
    CHECK(motor.applied_duty_permille == 1000U && motor.output_active);
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_COAST, 0U) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(motor.output_known && motor.output_active);
    /* 正转中直接发反向：自动刹车并挂起，由 dc_motor_update 在 guard 后执行。 */
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_REVERSE, 1U) == MOTOR_OK);
    CHECK(motor.output_mode == DC_MOTOR_OUTPUT_BRAKE);
    CHECK(motor.pending_valid && motor.pending_mode == DC_MOTOR_OUTPUT_REVERSE);
    CHECK(dc_motor_update(&motor, 99U) == MOTOR_OK);
    CHECK(motor.output_mode == DC_MOTOR_OUTPUT_BRAKE && motor.pending_valid);
    CHECK(dc_motor_update(&motor, 100U) == MOTOR_OK);
    CHECK(!motor.pending_valid);
    CHECK(fake.output_mode == DC_MOTOR_OUTPUT_REVERSE && fake.duty_permille == 1U);

    /* STOP 必须清掉挂起目标，不能事后自己又转起来。 */
    fake.now = 5000U;
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_FORWARD, 500U) == MOTOR_OK);
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_REVERSE, 1U) == MOTOR_OK);
    CHECK(motor.pending_valid);
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(!motor.pending_valid);
    CHECK(dc_motor_update(&motor, 9000U) == MOTOR_OK);
    CHECK(fake.output_mode == DC_MOTOR_OUTPUT_BRAKE && fake.duty_permille == 0U);

    fake.now = 5100U;
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_REVERSE, 1U) == MOTOR_OK);
    CHECK(fake.output_mode == DC_MOTOR_OUTPUT_REVERSE && fake.duty_permille == 1U);
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(fake.output_mode == DC_MOTOR_OUTPUT_BRAKE && fake.duty_permille == 0U);

    /* 不驱动模式的占空比被忽略，不再当作参数错误。 */
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_BRAKE, 500U) == MOTOR_OK);
    CHECK(motor.applied_duty_permille == 0U);
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_FORWARD, 1001U) == MOTOR_ERR_RANGE);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK((snapshot.valid_fields & DC_MOTOR_VALID_TARGET) == 0U);
    CHECK(snapshot.target_rpm == 0U);
    CHECK(snapshot.output_mode == DC_MOTOR_OUTPUT_BRAKE &&
          snapshot.applied_duty_permille == 0U);
    /* COAST 放在快照之后：它会写入 last_result，影响快照结果判定。 */
    CHECK(dc_motor_set_output(&motor, DC_MOTOR_OUTPUT_COAST, 1U) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(balanced(&fake));
    return 0;
}

static int test_running_set_zero_retains_permission(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_snapshot snapshot;
    CHECK(start_running(&motor, &fake, 700) == 0);
    CHECK(dc_motor_set_velocity(&motor, 900) == MOTOR_OK);
    CHECK(fake.rpm == 900U && fake.enabled && fake.applies == 3U);
    CHECK(dc_motor_set_velocity(&motor, 0) == MOTOR_OK);
    CHECK(fake.rpm == 0U && fake.enabled && fake.applies == 4U);
    CHECK(motor.authorized && motor.enabled && motor.target_valid);
    CHECK(!motor.output_active && !motor.stop_requested);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.target_rpm == 0U);
    CHECK((snapshot.valid_fields & DC_MOTOR_VALID_TARGET) != 0U);
    CHECK(snapshot.state_flags == DC_MOTOR_STATE_ENABLED);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_RANGE);
    CHECK(motor.authorized && fake.applies == 4U);
    CHECK(dc_motor_set_velocity(&motor, 1000) == MOTOR_OK);
    CHECK(fake.applies == 5U && fake.rpm == 1000U && fake.enabled);
    CHECK(motor.authorized && motor.output_active);
    CHECK(dc_motor_generation(&motor) == 0U);
    CHECK(balanced(&fake));
    return 0;
}

static int test_stop_and_disable_restart_gate(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_snapshot snapshot;
    CHECK(start_running(&motor, &fake, 1000) == 0);
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(fake.applies == 3U && fake.rpm == 0U && !fake.enabled);
    CHECK(motor.enabled && !motor.authorized && motor.stop_requested);
    CHECK(motor.target_valid && motor.target_rpm == 1000U);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_set_velocity(&motor, 1500) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, 0) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, 1800) == MOTOR_OK);
    CHECK(fake.applies == 3U && !fake.enabled);
    CHECK(!motor.authorized && motor.stop_requested);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.target_rpm == 1800U);
    CHECK(snapshot.state_flags == (DC_MOTOR_STATE_ENABLED |
                                   DC_MOTOR_STATE_STOP_REQUESTED));
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 4U && fake.rpm == 1800U && fake.enabled);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_disable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 5U && fake.rpm == 0U && !fake.enabled);
    CHECK(!motor.enabled && !motor.authorized && motor.stop_requested);
    CHECK(motor.target_rpm == 1800U && motor.target_valid);
    CHECK(dc_motor_generation(&motor) == 2U);
    CHECK(dc_motor_set_velocity(&motor, 2000) == MOTOR_OK);
    CHECK(fake.applies == 5U);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 6U && fake.rpm == 2000U && fake.enabled);
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(dc_motor_generation(&motor) == 4U && fake.applies == 8U);
    CHECK(dc_motor_disable(&motor) == MOTOR_OK);
    CHECK(dc_motor_generation(&motor) == 5U);
    CHECK(balanced(&fake));
    return 0;
}

static int test_watchdog_clear_never_restarts(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_snapshot snapshot;
    CHECK(start_running(&motor, &fake, 1100) == 0);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_OK);
    CHECK(motor.watchdog_latched && !motor.authorized);
    CHECK(motor.enabled && motor.stop_requested && motor.output_known);
    CHECK(fake.applies == 3U && fake.rpm == 0U && !fake.enabled);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_OK);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_OK);
    CHECK(fake.applies == 3U && dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.state_flags == (DC_MOTOR_STATE_ENABLED |
        DC_MOTOR_STATE_STOP_REQUESTED | DC_MOTOR_STATE_WATCHDOG));
    CHECK(snapshot.target_rpm == 1100U);
    CHECK(dc_motor_set_velocity(&motor, 1200) == MOTOR_OK);
    CHECK(fake.applies == 3U);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_FAULT);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_FAULT,
                         HOST_PROTOCOL_RESULT_FAULT) == 0);
    dc_motor_clear_watchdog(&motor);
    CHECK(!motor.watchdog_latched && !motor.authorized && motor.enabled);
    CHECK(fake.applies == 3U && dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_set_velocity(&motor, 1300) == MOTOR_OK);
    CHECK(fake.applies == 3U && !motor.authorized);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK((snapshot.state_flags & DC_MOTOR_STATE_WATCHDOG) == 0U);
    CHECK((snapshot.state_flags & DC_MOTOR_STATE_OUTPUT_ACTIVE) == 0U);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 4U && fake.rpm == 1300U && fake.enabled);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_OK);
    CHECK(dc_motor_generation(&motor) == 2U && fake.applies == 5U);
    dc_motor_clear_watchdog(&motor);
    dc_motor_clear_watchdog(&motor);
    CHECK(fake.applies == 5U && !motor.authorized);
    CHECK(balanced(&fake));
    return 0;
}

static int test_watchdog_failure_is_retryable(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    CHECK(start_running(&motor, &fake, 1400) == 0);
    fake.apply_result = MOTOR_ERR_TIMEOUT;
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_ERR_TIMEOUT);
    CHECK(motor.watchdog_latched && !motor.authorized);
    CHECK(!motor.output_known && motor.enabled);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_TIMEOUT,
                         HOST_PROTOCOL_RESULT_TIMEOUT) == 0);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_ERR_TIMEOUT);
    CHECK(dc_motor_generation(&motor) == 2U && fake.applies == 4U);
    dc_motor_clear_watchdog(&motor);
    CHECK(!motor.authorized && !motor.output_known && fake.applies == 4U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_TIMEOUT,
                         HOST_PROTOCOL_RESULT_TIMEOUT) == 0);
    fake.apply_result = MOTOR_OK;
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_OK);
    CHECK(fake.applies == 5U && dc_motor_generation(&motor) == 3U);
    CHECK(motor.output_known && !motor.output_active);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_OK);
    CHECK(fake.applies == 5U && dc_motor_generation(&motor) == 3U);
    dc_motor_clear_watchdog(&motor);
    CHECK(dc_motor_set_velocity(&motor, 1500) == MOTOR_OK);
    CHECK(fake.applies == 5U);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 6U && fake.rpm == 1500U);
    CHECK(balanced(&fake));
    return 0;
}

static int test_unconfigured_and_invalid_arguments(void)
{
    struct dc_motor motor = {0};
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_NOT_INITIALIZED,
                         HOST_PROTOCOL_RESULT_NOT_INITIALIZED) == 0);
    CHECK(dc_motor_set_velocity(&motor, 1) == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(dc_motor_stop(&motor) == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(dc_motor_disable(&motor) == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(dc_motor_init(&motor, NULL) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(dc_motor_set_velocity(&motor, 1) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(dc_motor_stop(&motor) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(dc_motor_disable(&motor) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(dc_motor_latch_watchdog(&motor) == MOTOR_ERR_NOT_CONFIGURED);
    dc_motor_clear_watchdog(&motor);
    CHECK(dc_motor_generation(&motor) == 0U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_NOT_CONFIGURED,
                         HOST_PROTOCOL_RESULT_NOT_CONFIGURED) == 0);
    config.configured = false;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_NOT_CONFIGURED,
                         HOST_PROTOCOL_RESULT_NOT_CONFIGURED) == 0);
    CHECK(dc_motor_stop(&motor) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(dc_motor_set_velocity(&motor, -1) == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(fake.applies == 0U && fake.voltage_reads == 0U &&
          fake.fault_reads == 0U);
    CHECK(!motor.enabled && !motor.authorized && !motor.target_valid);
    CHECK(dc_motor_init(NULL, &config) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_set_velocity(NULL, 1) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_enable(NULL) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_stop(NULL) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_disable(NULL) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_latch_watchdog(NULL) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_get_snapshot(&motor, NULL) == MOTOR_ERR_INVALID);
    CHECK(empty_snapshot(NULL, MOTOR_ERR_INVALID,
                         HOST_PROTOCOL_RESULT_INVALID_PARAMETER) == 0);
    dc_motor_clear_watchdog(NULL);
    CHECK(dc_motor_generation(NULL) == 0U);
    CHECK(balanced(&fake));
    return 0;
}

static int test_malformed_config_and_no_locks(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    config.apply = NULL;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_INVALID);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_INVALID,
                         HOST_PROTOCOL_RESULT_INVALID_PARAMETER) == 0);
    config.apply = fake_apply;
    config.max_rpm = 0U;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_stop(&motor) == MOTOR_ERR_INVALID);
    config.max_rpm = 3000U;
    config.unlock = NULL;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_set_velocity(&motor, 10) == MOTOR_ERR_INVALID);
    config.lock = NULL;
    config.unlock = fake_unlock;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_ERR_INVALID);
    CHECK(dc_motor_disable(&motor) == MOTOR_ERR_INVALID);
    CHECK(fake.applies == 0U && balanced(&fake));
    config.unlock = NULL;
    fake.expect_lock = false;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, 250) == MOTOR_OK);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(fake.applies == 3U);
    CHECK(balanced(&fake));
    /* Copying config before resetting motor preserves an aliased re-init. */
    CHECK(dc_motor_init(&motor, &motor.config) == MOTOR_OK);
    CHECK(!motor.enabled && !motor.authorized && !motor.target_valid);
    CHECK(fake.rpm == 0U && !fake.enabled && fake.applies == 4U);
    CHECK(dc_motor_generation(&motor) == 0U && balanced(&fake));
    return 0;
}

static int test_range_and_generation_wrap(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, -1) == MOTOR_ERR_RANGE);
    CHECK(dc_motor_set_velocity(&motor, INT32_MIN) == MOTOR_ERR_RANGE);
    CHECK(dc_motor_set_velocity(&motor, 3001) == MOTOR_ERR_RANGE);
    CHECK(!motor.target_valid && fake.applies == 1U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_RANGE,
                         HOST_PROTOCOL_RESULT_RANGE) == 0);
    CHECK(dc_motor_set_velocity(&motor, 3000) == MOTOR_OK);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, 3001) == MOTOR_ERR_RANGE);
    CHECK(motor.target_rpm == 3000U && motor.authorized);
    CHECK(fake.rpm == 3000U && fake.applies == 2U);
    motor.generation = UINT32_MAX;
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(dc_motor_generation(&motor) == 0U);
    CHECK(dc_motor_disable(&motor) == MOTOR_OK);
    CHECK(dc_motor_generation(&motor) == 1U);
    config.max_rpm = UINT32_MAX;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, INT32_MAX) == MOTOR_OK);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.rpm == (uint32_t)INT32_MAX && fake.enabled);
    CHECK(balanced(&fake));
    return 0;
}

static int test_callback_errors_and_protocol_mapping(void)
{
    static const struct {
        int callback_result, motor_result;
        uint16_t protocol_result;
    } cases[] = {
        { MOTOR_ERR_INVALID, MOTOR_ERR_INVALID,
          HOST_PROTOCOL_RESULT_INVALID_PARAMETER },
        { MOTOR_ERR_NOT_INITIALIZED, MOTOR_ERR_NOT_INITIALIZED,
          HOST_PROTOCOL_RESULT_NOT_INITIALIZED },
        { MOTOR_ERR_NOT_IMPLEMENTED, MOTOR_ERR_NOT_IMPLEMENTED,
          HOST_PROTOCOL_RESULT_NOT_SUPPORTED },
        { MOTOR_ERR_TIMEOUT, MOTOR_ERR_TIMEOUT, HOST_PROTOCOL_RESULT_TIMEOUT },
        { MOTOR_ERR_IO, MOTOR_ERR_IO, HOST_PROTOCOL_RESULT_COMMUNICATION },
        { MOTOR_ERR_PROTOCOL, MOTOR_ERR_PROTOCOL, HOST_PROTOCOL_RESULT_PROTOCOL },
        { MOTOR_ERR_DEVICE, MOTOR_ERR_DEVICE,
          HOST_PROTOCOL_RESULT_DEVICE_REJECTED },
        { MOTOR_ERR_BUSY, MOTOR_ERR_BUSY, HOST_PROTOCOL_RESULT_BUSY },
        { MOTOR_ERR_RANGE, MOTOR_ERR_RANGE, HOST_PROTOCOL_RESULT_RANGE },
        { MOTOR_ERR_FAULT, MOTOR_ERR_FAULT, HOST_PROTOCOL_RESULT_FAULT },
        { MOTOR_ERR_NOT_CONFIGURED, MOTOR_ERR_NOT_CONFIGURED,
          HOST_PROTOCOL_RESULT_NOT_CONFIGURED },
        { 1, MOTOR_ERR_IO, HOST_PROTOCOL_RESULT_COMMUNICATION },
        { -1234, MOTOR_ERR_IO, HOST_PROTOCOL_RESULT_COMMUNICATION }
    };
    size_t index;
    for (index = 0U; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        struct dc_motor motor;
        struct fake_output fake;
        struct dc_motor_config config = fake_config(&fake);
        fake.apply_result = cases[index].callback_result;
        CHECK(dc_motor_init(&motor, &config) == cases[index].motor_result);
        CHECK(!motor.output_known && !motor.authorized && !motor.enabled);
        CHECK(empty_snapshot(&motor, cases[index].motor_result,
                             cases[index].protocol_result) == 0);
        CHECK(fake.voltage_reads == 0U && fake.fault_reads == 0U);
        CHECK(dc_motor_set_velocity(&motor, 450) == MOTOR_OK);
        CHECK(!motor.authorized && fake.applies == 1U);
        CHECK(empty_snapshot(&motor, MOTOR_ERR_IO,
                             HOST_PROTOCOL_RESULT_COMMUNICATION) == 0);
        fake.apply_result = MOTOR_OK;
        CHECK(dc_motor_disable(&motor) == MOTOR_OK);
        CHECK(motor.output_known && !motor.output_active);
        fake.apply_result = cases[index].callback_result;
        CHECK(dc_motor_enable(&motor) == cases[index].motor_result);
        CHECK(!motor.authorized && !motor.output_known && !motor.enabled);
        CHECK(empty_snapshot(&motor, cases[index].motor_result,
                             cases[index].protocol_result) == 0);
        CHECK(dc_motor_generation(&motor) == 2U);
        fake.apply_result = MOTOR_OK;
        CHECK(dc_motor_stop(&motor) == MOTOR_OK);
        CHECK(dc_motor_enable(&motor) == MOTOR_OK);
        CHECK(motor.authorized && motor.output_known && motor.output_active);
        CHECK(fake.rpm == 450U && fake.enabled);
        CHECK(balanced(&fake));
    }
    return 0;
}

static int test_output_failures_never_claim_stopped(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_snapshot snapshot;
    CHECK(start_running(&motor, &fake, 1600) == 0);
    fake.apply_result = MOTOR_ERR_IO;
    CHECK(dc_motor_stop(&motor) == MOTOR_ERR_IO);
    CHECK(!motor.authorized && !motor.output_known && motor.enabled);
    CHECK(motor.target_rpm == 1600U && motor.stop_requested);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_IO,
                         HOST_PROTOCOL_RESULT_COMMUNICATION) == 0);
    CHECK(dc_motor_set_velocity(&motor, 1700) == MOTOR_OK);
    CHECK(fake.applies == 3U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_IO,
                         HOST_PROTOCOL_RESULT_COMMUNICATION) == 0);
    CHECK(dc_motor_disable(&motor) == MOTOR_ERR_IO);
    CHECK(!motor.enabled && !motor.authorized && !motor.output_known);
    CHECK(dc_motor_generation(&motor) == 2U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_IO,
                         HOST_PROTOCOL_RESULT_COMMUNICATION) == 0);
    fake.apply_result = MOTOR_OK;
    CHECK(dc_motor_stop(&motor) == MOTOR_OK);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    CHECK(snapshot.state_flags == DC_MOTOR_STATE_STOP_REQUESTED);
    CHECK(snapshot.target_rpm == 1700U);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    fake.apply_result = MOTOR_ERR_DEVICE;
    CHECK(dc_motor_set_velocity(&motor, 1800) == MOTOR_ERR_DEVICE);
    CHECK(!motor.authorized && !motor.output_known && motor.enabled);
    CHECK(dc_motor_generation(&motor) == 4U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_DEVICE,
                         HOST_PROTOCOL_RESULT_DEVICE_REJECTED) == 0);
    CHECK(dc_motor_set_velocity(&motor, 1900) == MOTOR_OK);
    CHECK(fake.applies == 7U); /* No automatic retry/restart after failed SET. */
    CHECK(empty_snapshot(&motor, MOTOR_ERR_IO,
                         HOST_PROTOCOL_RESULT_COMMUNICATION) == 0);
    fake.apply_result = MOTOR_OK;
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.rpm == 1900U && motor.authorized && motor.output_known);
    fake.apply_result = MOTOR_ERR_TIMEOUT;
    CHECK(dc_motor_set_velocity(&motor, 0) == MOTOR_ERR_TIMEOUT);
    CHECK(!motor.authorized && !motor.output_known);
    CHECK(dc_motor_generation(&motor) == 5U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_TIMEOUT,
                         HOST_PROTOCOL_RESULT_TIMEOUT) == 0);
    CHECK(balanced(&fake));
    return 0;
}

static int test_optional_sensors_and_valid_zero_values(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    struct dc_motor_snapshot snapshot;
    config.read_voltage = NULL;
    config.read_fault = NULL;
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.valid_fields == 0U);
    CHECK(snapshot.target_rpm == 0U && snapshot.voltage_mV == 0U &&
          snapshot.fault_code == 0U);
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    CHECK(dc_motor_set_velocity(&motor, 400) == MOTOR_OK);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.valid_fields == DC_MOTOR_VALID_TARGET);
    CHECK(snapshot.target_rpm == 400U);
    CHECK(fake.voltage_reads == 0U && fake.fault_reads == 0U);
    config = fake_config(&fake);
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, 0) == MOTOR_OK);
    fake.voltage = 0U;
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.valid_fields == 0x000dU);
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    CHECK(snapshot.target_rpm == 0U && snapshot.voltage_mV == 0U &&
          snapshot.fault_code == 0U); /* Real, valid zeros are allowed. */
    fake.voltage = UINT32_MAX;
    fake.fault_code = UINT32_MAX;
    fake.voltage_result = MOTOR_ERR_TIMEOUT;
    fake.fault_result = MOTOR_ERR_IO;
    memset(&snapshot, 0xa5, sizeof(snapshot));
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.result == HOST_PROTOCOL_RESULT_OK);
    CHECK(snapshot.valid_fields == DC_MOTOR_VALID_TARGET);
    CHECK(snapshot.voltage_mV == 0U && snapshot.fault_code == 0U);
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    CHECK((snapshot.state_flags & DC_MOTOR_STATE_FAULT) == 0U);
    CHECK((snapshot.valid_fields & 0x0002U) == 0U);
    fake.fault_result = MOTOR_OK;
    fake.fault_code = 0U;
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.valid_fields == (DC_MOTOR_VALID_TARGET |
                                   DC_MOTOR_VALID_FAULT));
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    fake.voltage_result = MOTOR_OK;
    fake.fault_result = MOTOR_ERR_PROTOCOL;
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(snapshot.valid_fields == (DC_MOTOR_VALID_TARGET |
                                   DC_MOTOR_VALID_VOLTAGE));
    CHECK(snapshot.voltage_mV == UINT32_MAX && snapshot.fault_code == 0U);
    CHECK(balanced(&fake));
    return 0;
}

static int test_fault_safety_and_explicit_recovery(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_snapshot snapshot;
    CHECK(start_running(&motor, &fake, 800) == 0);
    fake.fault_code = 0x12345678U;
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_ERR_FAULT);
    CHECK(snapshot.result == HOST_PROTOCOL_RESULT_FAULT);
    CHECK(snapshot.valid_fields == 0U && snapshot.state_valid == 0U &&
          snapshot.state_flags == 0U);
    CHECK(snapshot.target_rpm == 0U && snapshot.voltage_mV == 0U &&
          snapshot.fault_code == 0U);
    CHECK(motor.fault && !motor.authorized && motor.enabled);
    CHECK(fake.applies == 3U && fake.rpm == 0U && !fake.enabled);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_ERR_FAULT);
    CHECK(fake.applies == 3U); /* One stop for the observed fault. */
    CHECK(dc_motor_set_velocity(&motor, 900) == MOTOR_OK);
    CHECK(fake.applies == 3U && !motor.authorized);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_FAULT);
    CHECK(fake.applies == 3U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_FAULT,
                         HOST_PROTOCOL_RESULT_FAULT) == 0);
    fake.fault_code = 0U;
    CHECK(dc_motor_set_velocity(&motor, 1000) == MOTOR_OK);
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK(!motor.fault && !motor.authorized && fake.applies == 3U);
    CHECK((snapshot.state_flags & DC_MOTOR_STATE_FAULT) == 0U);
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 4U && fake.rpm == 1000U && fake.enabled);
    fake.fault_code = 42U;
    CHECK(dc_motor_set_velocity(&motor, 1100) == MOTOR_ERR_FAULT);
    CHECK(motor.target_rpm == 1000U && !motor.authorized);
    CHECK(fake.applies == 5U && !fake.enabled);
    CHECK(dc_motor_generation(&motor) == 2U);
    fake.fault_code = 0U;
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.rpm == 1000U && fake.applies == 6U);
    fake.fault_code = 99U;
    fake.apply_result = MOTOR_ERR_DEVICE;
    CHECK(empty_snapshot(&motor, MOTOR_ERR_DEVICE,
                         HOST_PROTOCOL_RESULT_DEVICE_REJECTED) == 0);
    CHECK(motor.fault && !motor.authorized && !motor.output_known);
    CHECK(dc_motor_generation(&motor) == 3U);
    CHECK(balanced(&fake));
    return 0;
}

static int test_fault_reader_failure_blocks_enable_and_live_set(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_snapshot snapshot;
    CHECK(start_running(&motor, &fake, 600) == 0);
    fake.fault_code = UINT32_MAX; /* Callback writes a value even on failure. */
    fake.fault_result = MOTOR_ERR_TIMEOUT;
    CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
    CHECK((snapshot.valid_fields & DC_MOTOR_VALID_FAULT) == 0U);
    CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
    CHECK((snapshot.state_flags & DC_MOTOR_STATE_OUTPUT_ACTIVE) != 0U);
    CHECK(!motor.fault && motor.authorized && fake.applies == 2U);
    CHECK(dc_motor_set_velocity(&motor, 0) == MOTOR_OK);
    CHECK(motor.authorized && fake.applies == 3U && fake.rpm == 0U);
    CHECK(dc_motor_set_velocity(&motor, 700) == MOTOR_ERR_TIMEOUT);
    CHECK(motor.target_rpm == 0U && !motor.authorized);
    CHECK(!motor.fault && fake.applies == 4U && !fake.enabled);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_TIMEOUT,
                         HOST_PROTOCOL_RESULT_TIMEOUT) == 0);
    CHECK(dc_motor_set_velocity(&motor, 800) == MOTOR_OK);
    fake.fault_result = 1;
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_IO);
    CHECK(fake.applies == 4U && !motor.authorized && !motor.fault);
    fake.fault_result = MOTOR_OK;
    fake.fault_code = 0U;
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 5U && fake.rpm == 800U);
    fake.fault_result = MOTOR_ERR_PROTOCOL;
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_PROTOCOL);
    CHECK(!motor.authorized && fake.applies == 6U && !fake.enabled);
    CHECK(dc_motor_generation(&motor) == 2U);
    CHECK(empty_snapshot(&motor, MOTOR_ERR_PROTOCOL,
                         HOST_PROTOCOL_RESULT_PROTOCOL) == 0);
    CHECK(balanced(&fake));
    return 0;
}

static int test_idle_fault_invalidates_in_flight_enable(void)
{
    struct dc_motor motor;
    struct fake_output fake;
    struct dc_motor_config config = fake_config(&fake);
    CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
    CHECK(dc_motor_set_velocity(&motor, 500) == MOTOR_OK);
    /* ENABLE has sampled "healthy"; another unlocked reader then observes a
     * fault while still idle. That newer safety observation must fence ENABLE. */
    fake.interrupt_motor = &motor;
    fake.interrupt_operation = INTERRUPT_FAULT_SNAPSHOT;
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_BUSY);
    CHECK(fake.interrupt_result == MOTOR_ERR_FAULT);
    CHECK(motor.fault && !motor.authorized && !motor.enabled);
    CHECK(fake.applies == 1U && fake.rpm == 0U && !fake.enabled);
    CHECK(dc_motor_generation(&motor) == 1U);
    CHECK(dc_motor_enable(&motor) == MOTOR_ERR_FAULT);
    CHECK(dc_motor_generation(&motor) == 1U && fake.applies == 1U);
    fake.fault_code = 0U;
    CHECK(dc_motor_enable(&motor) == MOTOR_OK);
    CHECK(fake.applies == 2U && fake.rpm == 500U && fake.enabled);
    CHECK(balanced(&fake));
    return 0;
}

static int test_safety_interleavings_during_sensor_reads(void)
{
    int operation;
    for (operation = INTERRUPT_STOP; operation <= INTERRUPT_WATCHDOG;
         ++operation) {
        struct dc_motor motor;
        struct fake_output fake;
        struct dc_motor_config config = fake_config(&fake);
        CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
        CHECK(dc_motor_set_velocity(&motor, 700) == MOTOR_OK);
        fake.interrupt_motor = &motor;
        fake.interrupt_operation = operation;
        CHECK(dc_motor_enable(&motor) == MOTOR_ERR_BUSY);
        CHECK(fake.interrupt_result == MOTOR_OK);
        CHECK(!motor.authorized && !motor.output_active);
        CHECK(fake.applies == 2U && fake.rpm == 0U && !fake.enabled);
        CHECK(dc_motor_generation(&motor) == 1U);
        CHECK(balanced(&fake));
    }
    {
        struct dc_motor motor;
        struct fake_output fake;
        struct dc_motor_snapshot snapshot;
        CHECK(start_running(&motor, &fake, 1200) == 0);
        fake.interrupt_motor = &motor;
        fake.interrupt_operation = INTERRUPT_STOP;
        CHECK(dc_motor_set_velocity(&motor, 1300) == MOTOR_ERR_BUSY);
        CHECK(fake.interrupt_result == MOTOR_OK);
        CHECK(motor.target_rpm == 1200U && !motor.authorized);
        CHECK(fake.applies == 3U && !fake.enabled);
        CHECK(dc_motor_set_velocity(&motor, 1400) == MOTOR_OK);
        CHECK(dc_motor_enable(&motor) == MOTOR_OK);
        fake.interrupt_motor = &motor;
        fake.interrupt_operation = INTERRUPT_WATCHDOG;
        CHECK(dc_motor_get_snapshot(&motor, &snapshot) == MOTOR_OK);
        CHECK(fake.interrupt_result == MOTOR_OK);
        CHECK(snapshot.valid_fields == DC_MOTOR_VALID_TARGET);
        CHECK(snapshot.voltage_mV == 0U && snapshot.fault_code == 0U);
        CHECK(snapshot.state_valid == DC_MOTOR_STATE_MASK);
        CHECK(snapshot.state_flags == (DC_MOTOR_STATE_ENABLED |
            DC_MOTOR_STATE_STOP_REQUESTED | DC_MOTOR_STATE_WATCHDOG));
        CHECK(motor.watchdog_latched && !motor.authorized);
        CHECK(fake.applies == 5U && !fake.enabled);
        CHECK(dc_motor_generation(&motor) == 2U);
        CHECK(balanced(&fake));
    }
    {
        struct dc_motor motor;
        struct fake_output fake;
        struct dc_motor_config config = fake_config(&fake);
        CHECK(dc_motor_init(&motor, &config) == MOTOR_OK);
        CHECK(dc_motor_set_velocity(&motor, 500) == MOTOR_OK);
        fake.interrupt_motor = &motor;
        fake.interrupt_operation = INTERRUPT_SET_ZERO;
        CHECK(dc_motor_enable(&motor) == MOTOR_ERR_RANGE);
        CHECK(motor.target_valid && motor.target_rpm == 0U);
        CHECK(!motor.authorized && fake.applies == 1U);
        CHECK(dc_motor_generation(&motor) == 0U);
        CHECK(balanced(&fake));
    }
    return 0;
}

int main(void)
{
    static const struct {
        const char *name;
        int (*run)(void);
    } tests[] = {
        { "masks_and_boot", test_masks_and_boot },
        { "output_mode_control_and_boot", test_output_mode_control_and_boot },
        { "running_set_zero_retains_permission",
          test_running_set_zero_retains_permission },
        { "stop_and_disable_restart_gate", test_stop_and_disable_restart_gate },
        { "watchdog_clear_never_restarts", test_watchdog_clear_never_restarts },
        { "watchdog_failure_is_retryable", test_watchdog_failure_is_retryable },
        { "unconfigured_and_invalid_arguments",
          test_unconfigured_and_invalid_arguments },
        { "malformed_config_and_no_locks", test_malformed_config_and_no_locks },
        { "range_and_generation_wrap", test_range_and_generation_wrap },
        { "callback_errors_and_protocol_mapping",
          test_callback_errors_and_protocol_mapping },
        { "output_failures_never_claim_stopped",
          test_output_failures_never_claim_stopped },
        { "optional_sensors_and_valid_zero_values",
          test_optional_sensors_and_valid_zero_values },
        { "fault_safety_and_explicit_recovery",
          test_fault_safety_and_explicit_recovery },
        { "fault_reader_failure_blocks_enable_and_live_set",
          test_fault_reader_failure_blocks_enable_and_live_set },
        { "idle_fault_invalidates_in_flight_enable",
          test_idle_fault_invalidates_in_flight_enable },
        { "safety_interleavings_during_sensor_reads",
          test_safety_interleavings_during_sensor_reads }
    };
    size_t index;
    for (index = 0U; index < sizeof(tests) / sizeof(tests[0]); ++index) {
        if (tests[index].run() != 0) {
            fprintf(stderr, "FAILED: %s\n", tests[index].name);
            return 1;
        }
        printf("PASS %s\n", tests[index].name);
    }
    printf("DC controller: %u test groups passed\n",
           (unsigned)(sizeof(tests) / sizeof(tests[0])));
    return 0;
}
