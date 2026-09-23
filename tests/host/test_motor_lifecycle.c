#include <stdio.h>
#include <string.h>
#include "motor_base.h"
#include "test_support.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
    return 1; } } while (0)

static int init_result;
static int deinit_result;
static unsigned init_calls;
static unsigned deinit_calls;

static int test_init(struct motor_base *me)
{
    (void)me;
    init_calls++;
    return init_result;
}

static int test_deinit(struct motor_base *me)
{
    (void)me;
    deinit_calls++;
    return deinit_result;
}

static const struct motor_ops test_ops = {
    .capability_mask = 0U,
    .init = test_init,
    .deinit = test_deinit
};

static void reset_case(void)
{
    fake_freertos_reset();
    init_result = MOTOR_OK;
    deinit_result = MOTOR_OK;
    init_calls = 0U;
    deinit_calls = 0U;
}

static int test_repeat_construction_and_init(void)
{
    struct motor_base motor = {0};
    SemaphoreHandle_t original_mutex;

    reset_case();
    CHECK(motor_base_init(&motor, "unit", &test_ops, NULL, NULL, NULL) == MOTOR_OK);
    original_mutex = motor.mutex;
    CHECK(motor.is_constructed && !motor.is_initialized);
    CHECK(motor_base_init(&motor, "replacement", &test_ops, NULL, NULL, NULL) == MOTOR_ERR_BUSY);
    CHECK(motor.mutex == original_mutex);
    CHECK(strcmp(motor.name, "unit") == 0);
    CHECK(motor_init(&motor) == MOTOR_OK);
    CHECK(motor.is_initialized && motor.driver_init_attempted);
    CHECK(motor_init(&motor) == MOTOR_ERR_BUSY);
    CHECK(init_calls == 1U);
    CHECK(motor_deinit(&motor) == MOTOR_OK);
    CHECK(!motor.is_constructed && motor.mutex == NULL);
    CHECK(deinit_calls == 1U && fake_mutex_deleted == 1U);
    return 0;
}

static int test_deinit_before_start(void)
{
    struct motor_base motor = {0};
    reset_case();
    CHECK(motor_base_init(&motor, "unit", &test_ops, NULL, NULL, NULL) == MOTOR_OK);
    CHECK(motor_deinit(&motor) == MOTOR_OK);
    CHECK(deinit_calls == 0U);
    CHECK(fake_mutex_deleted == 1U);
    return 0;
}

static int test_failed_init_is_cleaned(void)
{
    struct motor_base motor = {0};
    reset_case();
    init_result = MOTOR_ERR_DEVICE;
    CHECK(motor_base_init(&motor, "unit", &test_ops, NULL, NULL, NULL) == MOTOR_OK);
    CHECK(motor_init(&motor) == MOTOR_ERR_DEVICE);
    CHECK(!motor.is_initialized && motor.driver_init_attempted);
    CHECK(motor_deinit(&motor) == MOTOR_OK);
    CHECK(deinit_calls == 1U);
    CHECK(!motor.is_constructed && motor.mutex == NULL);
    return 0;
}

static int test_failed_deinit_retains_object_for_retry(void)
{
    struct motor_base motor = {0};
    SemaphoreHandle_t original_mutex;
    reset_case();
    CHECK(motor_base_init(&motor, "unit", &test_ops, NULL, NULL, NULL) == MOTOR_OK);
    CHECK(motor_init(&motor) == MOTOR_OK);
    original_mutex = motor.mutex;
    deinit_result = MOTOR_ERR_IO;
    CHECK(motor_deinit(&motor) == MOTOR_ERR_IO);
    CHECK(motor.is_constructed && motor.is_initialized && motor.mutex == original_mutex);
    CHECK(fake_mutex_deleted == 0U);
    deinit_result = MOTOR_OK;
    CHECK(motor_deinit(&motor) == MOTOR_OK);
    CHECK(!motor.is_constructed && fake_mutex_deleted == 1U);
    return 0;
}

int main(void)
{
    CHECK(test_repeat_construction_and_init() == 0);
    CHECK(test_deinit_before_start() == 0);
    CHECK(test_failed_init_is_cleaned() == 0);
    CHECK(test_failed_deinit_retains_object_for_retry() == 0);
    puts("motor lifecycle host tests passed");
    return 0;
}
