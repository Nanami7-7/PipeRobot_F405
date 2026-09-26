#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_motor_port.h"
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
    struct motor_status status;
    int move_result;
    int stop_result;
    unsigned move_calls;
    unsigned stop_calls;
    unsigned status_calls;
    int64_t last_position;
};

struct port_fixture {
    struct fake_motor motor;
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
    struct host_motor_worker worker;
    struct host_motor_executor executor;
    struct host_motor_job_port port;
    struct host_motor_sync_port sync_port;
};

static struct fake_motor *fake_from_base(struct motor_base *base)
{
    return (struct fake_motor *)base;
}

static int fake_init(struct motor_base *base)
{
    (void)base;
    return MOTOR_OK;
}

static int fake_deinit(struct motor_base *base)
{
    (void)base;
    return MOTOR_OK;
}

static int fake_stop(struct motor_base *base)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->stop_calls;
    return motor->stop_result;
}

static int fake_move_relative(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->move_calls;
    motor->last_position = position;
    return motor->move_result;
}

static int fake_get_status(struct motor_base *base, struct motor_status *status)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->status_calls;
    *status = motor->status;
    return MOTOR_OK;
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

static const struct motor_feedback_ops fake_motor_feedback_ops = {
    .capability_mask = MOTOR_CAP_GET_STATUS,
    .get_status = fake_get_status
};

static int fixture_init_components(struct port_fixture *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    fake_freertos_reset();

    fixture->motor.move_result = MOTOR_OK;
    fixture->motor.stop_result = MOTOR_OK;
    fixture->motor.status.valid_fields = MOTOR_STATUS_VALID_POSITION |
                                         MOTOR_STATUS_VALID_VELOCITY;
    fixture->motor.status.position = 123456;
    fixture->motor.status.velocity = -27;
    fixture->axes[0] = &fixture->motor.base;

    CHECK(motor_base_init(&fixture->motor.base,
                          "port-test-axis",
                          &fake_motor_ops,
                          &fake_motor_motion_ops,
                          &fake_motor_feedback_ops,
                          NULL) == MOTOR_OK);
    CHECK(motor_init(&fixture->motor.base) == MOTOR_OK);
    CHECK(host_motor_worker_init(&fixture->worker, fixture->axes) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_executor_init(&fixture->executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    return 0;
}

static int fixture_init(struct port_fixture *fixture)
{
    CHECK(fixture_init_components(fixture) == 0);
    CHECK(host_motor_executor_bind(&fixture->executor, &fixture->worker) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_sync_port_init(&fixture->sync_port,
                                    &fixture->port,
                                    &fixture->executor) ==
          HOST_MOTOR_PORT_OK);
    return 0;
}

static int fixture_deinit(struct port_fixture *fixture)
{
    CHECK(host_motor_sync_port_deinit(&fixture->sync_port, &fixture->port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(host_motor_executor_unbind(&fixture->executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_deinit(&fixture->executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_worker_deinit(&fixture->worker) == HOST_MOTOR_WORKER_OK);
    CHECK(motor_deinit(&fixture->motor.base) == MOTOR_OK);
    return 0;
}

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

static struct host_motor_job make_status_job(uint16_t sequence)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.source = HOST_MOTOR_JOB_SOURCE_STATUS;
    job.response_kind = HOST_MOTOR_JOB_RESPONSE_STATUS;
    job.operation = HOST_MOTOR_JOB_GET_STATUS;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_GET_STATUS;
    job.axis = 1U;
    return job;
}

static struct host_motor_job make_internal_stop_job(uint16_t sequence)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.response_required = false;
    job.source = HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY;
    job.response_kind = HOST_MOTOR_JOB_RESPONSE_NONE;
    job.operation = HOST_MOTOR_JOB_STOP;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_STOP;
    job.axis = 1U;
    return job;
}

static int test_job_completion_metadata_and_unconsumed_completion(void)
{
    struct port_fixture fixture;
    struct host_motor_job status_job;
    struct host_motor_job move_job;
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    status_job = make_status_job(0x2345U);
    CHECK(host_motor_job_port_submit(&fixture.port, &status_job) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.status_calls == 1U);
    CHECK(fixture.motor.move_calls == 0U);

    /* 尚未消费上一个 Completion 时，不执行或覆盖后续 Job。 */
    move_job = make_move_job(0x3456U, -9876);
    CHECK(host_motor_job_port_submit(&fixture.port, &move_job) ==
          HOST_MOTOR_PORT_ERR_COMPLETION_FULL);
    CHECK(fixture.motor.move_calls == 0U);

    CHECK(host_motor_job_port_pop_completion(&fixture.port, &completion) ==
          HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(completion.operation == HOST_MOTOR_JOB_GET_STATUS);
    CHECK(completion.sequence == status_job.sequence);
    CHECK(completion.command == status_job.command);
    CHECK(completion.axis == status_job.axis);
    CHECK(completion.response_required == status_job.response_required);
    CHECK(completion.source == status_job.source);
    CHECK(completion.response_kind == status_job.response_kind);
    CHECK(completion.status_valid);
    CHECK(completion.status.position == fixture.motor.status.position);

    /* 普通命令也保留默认的响应元数据和完整身份。 */
    CHECK(host_motor_job_port_submit(&fixture.port, &move_job) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.move_calls == 1U);
    CHECK(fixture.motor.last_position == move_job.argument.position);
    CHECK(host_motor_job_port_pop_completion(&fixture.port, &completion) ==
          HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(completion.operation == move_job.operation);
    CHECK(completion.sequence == move_job.sequence);
    CHECK(completion.command == move_job.command);
    CHECK(completion.axis == move_job.axis);
    CHECK(completion.response_required == move_job.response_required);
    CHECK(completion.source == move_job.source);
    CHECK(completion.response_kind == move_job.response_kind);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_safety_path_validation_and_deinit_constraints(void)
{
    struct port_fixture fixture;
    struct host_motor_job move_job;
    struct host_motor_job stop_job;
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    move_job = make_move_job(0x4567U, 55);
    stop_job = make_internal_stop_job(0x5678U);

    CHECK(host_motor_job_port_submit_safety(&fixture.port, &move_job) ==
          HOST_MOTOR_PORT_ERR_INVALID_JOB);
    CHECK(host_motor_job_port_submit(&fixture.port, &stop_job) ==
          HOST_MOTOR_PORT_ERR_INVALID_JOB);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture.motor.stop_calls == 0U);

    CHECK(host_motor_job_port_submit_safety(&fixture.port, &stop_job) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.stop_calls == 1U);
    CHECK(host_motor_sync_port_deinit(&fixture.sync_port, &fixture.port) ==
          HOST_MOTOR_PORT_ERR_BUSY);

    CHECK(host_motor_job_port_pop_completion(&fixture.port, &completion) ==
          HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(completion.operation == stop_job.operation);
    CHECK(completion.sequence == stop_job.sequence);
    CHECK(completion.command == stop_job.command);
    CHECK(completion.axis == stop_job.axis);
    CHECK(!completion.response_required);
    CHECK(completion.source == HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY);
    CHECK(completion.response_kind == HOST_MOTOR_JOB_RESPONSE_NONE);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_init_requires_ready_idle_executor_and_deinit_is_ordered(void)
{
    struct port_fixture fixture = {0};
    struct host_motor_job job;
    struct host_motor_completion completion;

    CHECK(host_motor_sync_port_init(NULL, &fixture.port, &fixture.executor) ==
          HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_sync_port_init(&fixture.sync_port, NULL,
                                    &fixture.executor) ==
          HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_sync_port_init(&fixture.sync_port, &fixture.port,
                                    &fixture.executor) ==
          HOST_MOTOR_PORT_ERR_NOT_INITIALIZED);

    CHECK(fixture_init_components(&fixture) == 0);
    CHECK(host_motor_sync_port_init(&fixture.sync_port, &fixture.port,
                                    &fixture.executor) ==
          HOST_MOTOR_PORT_ERR_NOT_BOUND);
    CHECK(host_motor_executor_bind(&fixture.executor, &fixture.worker) ==
          HOST_MOTOR_EXECUTOR_OK);

    /* 包装前要求底层 Worker 完全空闲（含队列和 Completion）。 */
    job = make_move_job(0x6789U, 12);
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_sync_port_init(&fixture.sync_port, &fixture.port,
                                    &fixture.executor) ==
          HOST_MOTOR_PORT_ERR_BUSY);
    CHECK(host_motor_executor_poll(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == job.sequence);
    CHECK(host_motor_sync_port_init(&fixture.sync_port, &fixture.port,
                                    &fixture.executor) ==
          HOST_MOTOR_PORT_OK);
    CHECK(host_motor_sync_port_init(&fixture.sync_port, &fixture.port,
                                    &fixture.executor) ==
          HOST_MOTOR_PORT_ERR_BUSY);

    /* 解除绑定前也必须等到底层 Worker 无排队任务或 Completion。 */
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_sync_port_deinit(&fixture.sync_port, &fixture.port) ==
          HOST_MOTOR_PORT_ERR_BUSY);
    CHECK(host_motor_executor_poll(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_pop_completion(&fixture.executor, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_sync_port_deinit(&fixture.sync_port, &fixture.port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.port.ops == NULL);
    CHECK(fixture.port.context == NULL);
    CHECK(!fixture.sync_port.initialized);
    CHECK(host_motor_sync_port_deinit(&fixture.sync_port, &fixture.port) ==
          HOST_MOTOR_PORT_ERR_NOT_INITIALIZED);

    CHECK(host_motor_executor_unbind(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_executor_deinit(&fixture.executor) ==
          HOST_MOTOR_EXECUTOR_OK);
    CHECK(host_motor_worker_deinit(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(motor_deinit(&fixture.motor.base) == MOTOR_OK);
    return 0;
}

int main(void)
{
    CHECK(test_job_completion_metadata_and_unconsumed_completion() == 0);
    CHECK(test_safety_path_validation_and_deinit_constraints() == 0);
    CHECK(test_init_requires_ready_idle_executor_and_deinit_is_ordered() == 0);
    puts("host motor port tests passed");
    return 0;
}
