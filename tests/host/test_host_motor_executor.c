#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_motor_executor.h"
#include "motor_base.h"
#include "test_support.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct fake_motor {
    struct motor_base base;
    int init_result;
    int deinit_result;
    int move_result;
    int stop_result;
    unsigned move_calls;
    unsigned stop_calls;
    int64_t last_position;
};

struct executor_fixture {
    struct fake_motor motor;
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
    struct host_motor_worker worker;
    struct host_motor_executor executor;
};

static struct fake_motor *fake_from_base(struct motor_base *base)
{
    return (struct fake_motor *)base;
}

static int fake_init(struct motor_base *base)
{
    return fake_from_base(base)->init_result;
}

static int fake_deinit(struct motor_base *base)
{
    return fake_from_base(base)->deinit_result;
}

static int fake_move_relative(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->move_calls;
    motor->last_position = position;
    return motor->move_result;
}

static int fake_stop(struct motor_base *base)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->stop_calls;
    return motor->stop_result;
}

static const struct motor_ops fake_motor_ops = {
    .capability_mask = MOTOR_CAP_STOP,
    .init = fake_init,
    .deinit = fake_deinit,
    .stop = fake_stop
};

static const struct motor_motion_ops fake_motor_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE,
    .move_relative = fake_move_relative
};

static struct host_motor_job make_move_job(uint16_t sequence, int64_t position)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_MOVE_RELATIVE;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_MOVE_RELATIVE;
    job.axis = 1U;
    job.argument.position = position;
    return job;
}

static struct host_motor_job make_stop_job(uint16_t sequence)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_STOP;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_STOP;
    job.axis = 1U;
    return job;
}

static int fixture_init(struct executor_fixture *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    fake_freertos_reset();

    fixture->motor.init_result = MOTOR_OK;
    fixture->motor.deinit_result = MOTOR_OK;
    fixture->motor.move_result = MOTOR_OK;
    fixture->motor.stop_result = MOTOR_OK;
    fixture->axes[0] = &fixture->motor.base;

    CHECK(motor_base_init(&fixture->motor.base,
                          "executor-test-axis",
                          &fake_motor_ops,
                          &fake_motor_motion_ops,
                          NULL,
                          NULL) == MOTOR_OK);
    CHECK(motor_init(&fixture->motor.base) == MOTOR_OK);
    CHECK(host_motor_worker_init(&fixture->worker, fixture->axes) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_executor_init(&fixture->executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_bind(&fixture->executor, &fixture->worker) ==
          HOST_MOTOR_EXECUTOR_OK);
    return 0;
}

static int fixture_deinit(struct executor_fixture *fixture)
{
    struct host_motor_completion completion;

    while (host_motor_executor_poll(&fixture->executor) ==
           HOST_MOTOR_WORKER_OK) {
        /* Drain pending jobs before detaching the borrowed Worker. */
    }
    while (host_motor_executor_pop_completion(&fixture->executor, &completion) ==
           HOST_MOTOR_WORKER_OK) {
        /* Drain published completions. */
    }
    CHECK(host_motor_executor_unbind(&fixture->executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_deinit(&fixture->executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_worker_deinit(&fixture->worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(motor_deinit(&fixture->motor.base) == MOTOR_OK);
    return 0;
}

static int test_lifecycle_and_invalid_arguments(void)
{
    struct host_motor_executor executor = HOST_MOTOR_EXECUTOR_INITIALIZER;
    struct host_motor_worker worker = HOST_MOTOR_WORKER_INITIALIZER;
    struct host_motor_job job = make_move_job(1U, 10);
    struct host_motor_completion completion;

    CHECK(host_motor_executor_init(NULL) ==
          HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_executor_bind(&executor, &worker) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED);
    CHECK(host_motor_executor_submit(&executor, &job) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED);
    CHECK(host_motor_executor_poll(&executor) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED);
    CHECK(host_motor_executor_pop_completion(&executor, &completion) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED);

    CHECK(host_motor_executor_init(&executor) == HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_init(&executor) ==
          HOST_MOTOR_EXECUTOR_ERR_ALREADY_INITIALIZED);
    CHECK(host_motor_executor_bind(&executor, NULL) ==
          HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_executor_bind(&executor, &worker) ==
          HOST_MOTOR_EXECUTOR_ERR_WORKER_NOT_INITIALIZED);
    CHECK(host_motor_executor_submit(&executor, NULL) ==
          HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_executor_poll(&executor) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND);
    CHECK(host_motor_executor_pop_completion(&executor, NULL) ==
          HOST_MOTOR_EXECUTOR_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_executor_pop_completion(&executor, &completion) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND);
    CHECK(host_motor_executor_unbind(&executor) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_BOUND);
    CHECK(host_motor_executor_deinit(&executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_deinit(&executor) ==
          HOST_MOTOR_EXECUTOR_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_bind_submit_poll_and_completion(void)
{
    struct executor_fixture fixture;
    struct host_motor_job job;
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_executor_bind(&fixture.executor, &fixture.worker) ==
          HOST_MOTOR_EXECUTOR_ERR_ALREADY_BOUND);

    job = make_move_job(10U, 123);
    CHECK(host_motor_executor_submit(&fixture.executor, &job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(host_motor_executor_poll(&fixture.executor) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.move_calls == 1U);
    CHECK(fixture.motor.last_position == 123);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.valid);
    CHECK(completion.sequence == 10U);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(host_motor_executor_poll(&fixture.executor) ==
          HOST_MOTOR_WORKER_ERR_EMPTY);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_ERR_EMPTY);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_safety_priority_and_worker_error_propagation(void)
{
    struct executor_fixture fixture;
    struct host_motor_job move_job;
    struct host_motor_job stop_job;
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    move_job = make_move_job(20U, 20);
    stop_job = make_stop_job(21U);
    CHECK(host_motor_executor_submit(&fixture.executor, &move_job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_executor_submit(&fixture.executor, &stop_job) ==
          HOST_MOTOR_WORKER_OK);

    CHECK(host_motor_executor_poll(&fixture.executor) == HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.stop_calls == 1U);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == 21U);

    fixture.motor.move_result = MOTOR_ERR_IO;
    CHECK(host_motor_executor_poll(&fixture.executor) == HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.move_calls == 1U);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == 20U);
    CHECK(completion.motor_result == MOTOR_ERR_IO);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_unbind_requires_idle_and_does_not_own_worker(void)
{
    struct executor_fixture fixture;
    struct host_motor_job job = make_move_job(30U, 30);
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_executor_submit(&fixture.executor, &job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_executor_unbind(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_ERR_BUSY);
    CHECK(host_motor_executor_poll(&fixture.executor) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_executor_unbind(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_deinit(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_OK);

    /* Executor 只借用 Worker；Worker 仍可独立销毁。 */
    CHECK(host_motor_worker_deinit(&fixture.worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(motor_deinit(&fixture.motor.base) == MOTOR_OK);
    return 0;
}

int main(void)
{
    CHECK(test_lifecycle_and_invalid_arguments() == 0);
    CHECK(test_bind_submit_poll_and_completion() == 0);
    CHECK(test_safety_priority_and_worker_error_propagation() == 0);
    CHECK(test_unbind_requires_idle_and_does_not_own_worker() == 0);
    puts("host motor executor tests passed");
    return 0;
}
