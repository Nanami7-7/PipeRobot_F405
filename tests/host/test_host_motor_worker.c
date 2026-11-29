#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_motor_worker.h"
#include "host_protocol.h"
#include "motor_base.h"
#include "test_support.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct fake_dc_output {
    unsigned calls;
    uint32_t rpm;
    bool enabled;
    int result;
};

static int fake_dc_apply(void *context, uint32_t rpm, bool enabled)
{
    struct fake_dc_output *output = (struct fake_dc_output *)context;
    ++output->calls;
    output->rpm = rpm;
    output->enabled = enabled;
    return output->result;
}

static int fake_dc_init(struct dc_motor *dc, struct fake_dc_output *output)
{
    const struct dc_motor_config config = {
        .configured = true,
        .max_rpm = 3000U,
        .context = output,
        .apply = fake_dc_apply
    };
    memset(output, 0, sizeof(*output));
    output->result = MOTOR_OK;
    return dc_motor_init(dc, &config);
}

struct fake_motor {
    struct motor_base base;
    int init_result;
    int deinit_result;
    int move_result;
    int stop_result;
    unsigned init_calls;
    unsigned deinit_calls;
    unsigned move_calls;
    unsigned stop_calls;
    int64_t last_position;
};

struct worker_fixture {
    struct fake_motor motor;
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
    struct host_motor_worker worker;
};

static struct fake_motor *fake_from_base(struct motor_base *base)
{
    return (struct fake_motor *)base;
}

static int fake_init(struct motor_base *base)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->init_calls;
    return motor->init_result;
}

static int fake_deinit(struct motor_base *base)
{
    struct fake_motor *motor = fake_from_base(base);
    ++motor->deinit_calls;
    return motor->deinit_result;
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

static int fixture_init(struct worker_fixture *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    fake_freertos_reset();

    fixture->motor.init_result = MOTOR_OK;
    fixture->motor.deinit_result = MOTOR_OK;
    fixture->motor.move_result = MOTOR_OK;
    fixture->motor.stop_result = MOTOR_OK;
    fixture->axes[0] = &fixture->motor.base;

    CHECK(motor_base_init(&fixture->motor.base,
                          "worker-test-axis",
                          &fake_motor_ops,
                          &fake_motor_motion_ops,
                          NULL,
                          NULL) == MOTOR_OK);
    CHECK(motor_init(&fixture->motor.base) == MOTOR_OK);
    CHECK(host_motor_worker_init(&fixture->worker, fixture->axes) ==
          HOST_MOTOR_WORKER_OK);
    return 0;
}

static int drain_worker(struct host_motor_worker *worker)
{
    struct host_motor_completion completion;

    while (host_motor_worker_pending_normal(worker) != 0U ||
           host_motor_worker_pending_safety(worker) != 0U) {
        CHECK(host_motor_worker_process_one(worker) == HOST_MOTOR_WORKER_OK);
    }

    while (host_motor_worker_pop_completion(worker, &completion) ==
           HOST_MOTOR_WORKER_OK) {
        CHECK(completion.valid);
    }
    CHECK(host_motor_worker_pending_completions(worker) == 0U);
    return 0;
}

static int fixture_deinit(struct worker_fixture *fixture)
{
    CHECK(drain_worker(&fixture->worker) == 0);
    CHECK(host_motor_worker_deinit(&fixture->worker) == HOST_MOTOR_WORKER_OK);
    CHECK(motor_deinit(&fixture->motor.base) == MOTOR_OK);
    CHECK(fixture->motor.deinit_calls == 1U);
    return 0;
}

static struct host_motor_job make_move_job_for_axis(
    uint16_t sequence,
    int64_t position,
    uint8_t axis)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_MOVE_RELATIVE;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_MOVE_RELATIVE;
    job.axis = axis;
    job.argument.position = position;
    return job;
}

static struct host_motor_job make_move_job(uint16_t sequence, int64_t position)
{
    return make_move_job_for_axis(sequence, position, 1U);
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

static struct host_motor_job make_enable_job(uint16_t sequence, uint8_t axis)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_ENABLE;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_ENABLE;
    job.axis = axis;
    return job;
}

static int test_uninitialized_api_results(void)
{
    struct host_motor_worker worker = {0};
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT] = {0};
    struct host_motor_job move_job = make_move_job(2U, 20);
    struct host_motor_job stop_job = make_stop_job(3U);
    struct host_motor_completion completion;
    const struct host_motor_worker_cancel_filter filter = {
        .match_axis = false,
        .axis = 0U,
        .motion_only = false
    };
    size_t cancelled_count = 99U;

    CHECK(!host_motor_worker_is_idle(&worker));
    CHECK(host_motor_worker_deinit(&worker) ==
          HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(host_motor_worker_submit(&worker, &move_job) ==
          HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(host_motor_worker_submit_safety(&worker, &stop_job) ==
          HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(host_motor_worker_process_one(&worker) ==
          HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(host_motor_worker_cancel_pending(
              &worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
              &cancelled_count) == HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(cancelled_count == 0U);

    cancelled_count = 99U;
    CHECK(host_motor_worker_cancel_pending_filtered(
              &worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter,
              &cancelled_count) == HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(cancelled_count == 0U);
    CHECK(host_motor_worker_pop_completion(&worker, &completion) ==
          HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    CHECK(host_motor_worker_pending_normal(&worker) == 0U);
    CHECK(host_motor_worker_pending_safety(&worker) == 0U);
    CHECK(host_motor_worker_pending_completions(&worker) == 0U);

    CHECK(host_motor_worker_init(&worker, axes) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_deinit(&worker) == HOST_MOTOR_WORKER_OK);
    return 0;
}

static int test_idle_includes_unconsumed_completion(void)
{
    struct worker_fixture fixture;
    struct host_motor_job job = make_move_job(4U, 40);
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_worker_is_idle(&fixture.worker));
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 0U);
    CHECK(host_motor_worker_pending_completions(&fixture.worker) == 1U);
    CHECK(!host_motor_worker_is_idle(&fixture.worker));
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_is_idle(&fixture.worker));
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_cancel_by_axis_and_motion_only(void)
{
    struct worker_fixture fixture;
    struct host_motor_job axis_one_move =
        make_move_job_for_axis(100U, 100, 1U);
    struct host_motor_job axis_two_enable = make_enable_job(101U, 2U);
    struct host_motor_job axis_two_move =
        make_move_job_for_axis(102U, 102, 2U);
    struct host_motor_job axis_three_move =
        make_move_job_for_axis(103U, 103, 3U);
    const struct host_motor_worker_cancel_filter filter = {
        .match_axis = true,
        .axis = 2U,
        .motion_only = true
    };
    struct host_motor_completion completion;
    size_t cancelled_count = 99U;

    CHECK(fixture_init(&fixture) == 0);
    axis_one_move.response_required = true;
    axis_one_move.source = HOST_MOTOR_JOB_SOURCE_COMMAND;
    axis_one_move.response_kind = HOST_MOTOR_JOB_RESPONSE_COMMAND;
    axis_two_move.response_required = true;
    axis_two_move.source = HOST_MOTOR_JOB_SOURCE_STATUS;
    axis_two_move.response_kind = HOST_MOTOR_JOB_RESPONSE_STATUS;
    axis_three_move.response_required = false;
    axis_three_move.source = HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY;
    axis_three_move.response_kind = HOST_MOTOR_JOB_RESPONSE_NONE;
    CHECK(host_motor_worker_submit(&fixture.worker, &axis_one_move) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &axis_two_enable) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &axis_two_move) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &axis_three_move) ==
          HOST_MOTOR_WORKER_OK);

    CHECK(host_motor_worker_cancel_pending_filtered(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == 2U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 2U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.cancelled);
    CHECK(completion.sequence == 101U);
    CHECK(completion.operation == HOST_MOTOR_JOB_ENABLE);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.cancelled);
    CHECK(completion.sequence == 102U);
    CHECK(completion.response_required);
    CHECK(completion.source == HOST_MOTOR_JOB_SOURCE_STATUS);
    CHECK(completion.response_kind == HOST_MOTOR_JOB_RESPONSE_STATUS);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_ERR_EMPTY);
    CHECK(host_motor_worker_cancel_pending(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == 2U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.cancelled);
    CHECK(completion.sequence == 100U);
    CHECK(completion.response_required);
    CHECK(completion.source == HOST_MOTOR_JOB_SOURCE_COMMAND);
    CHECK(completion.response_kind == HOST_MOTOR_JOB_RESPONSE_COMMAND);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.cancelled);
    CHECK(completion.sequence == 103U);
    CHECK(!completion.response_required);
    CHECK(completion.source == HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY);
    CHECK(completion.response_kind == HOST_MOTOR_JOB_RESPONSE_NONE);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_ERR_EMPTY);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_invalid_cancel_filters(void)
{
    struct worker_fixture fixture;
    struct host_motor_job job = make_move_job(200U, 200);
    struct host_motor_worker_cancel_filter filter;
    struct host_motor_completion completion;
    size_t cancelled_count = 99U;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_OK);

    cancelled_count = 99U;
    CHECK(host_motor_worker_cancel_pending_filtered(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, NULL,
              &cancelled_count) == HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    CHECK(cancelled_count == 0U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 1U);

    filter.match_axis = true;
    filter.axis = 0U;
    filter.motion_only = false;
    cancelled_count = 99U;
    CHECK(host_motor_worker_cancel_pending_filtered(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == 0U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 1U);

    filter.axis = (uint8_t)(HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT + 1U);
    cancelled_count = 99U;
    CHECK(host_motor_worker_cancel_pending_filtered(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter,
              &cancelled_count) == HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    CHECK(cancelled_count == 0U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 1U);

    filter.match_axis = false;
    filter.axis = 0U;
    filter.motion_only = true;
    CHECK(host_motor_worker_cancel_pending_filtered(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == 1U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == 200U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_cancel_completion_capacity_precheck(void)
{
    struct worker_fixture fixture;
    struct host_motor_job job;
    struct host_motor_worker_cancel_filter filter = {
        .match_axis = false,
        .axis = 0U,
        .motion_only = false
    };
    size_t cancelled_count = 99U;
    size_t index;

    CHECK(fixture_init(&fixture) == 0);
    for (index = 0U; index < HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY; ++index) {
        job = make_move_job((uint16_t)(250U + index), (int64_t)index);
        CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
              HOST_MOTOR_WORKER_OK);
    }

    /* Model a full Completion ring while pending Jobs are still present. */
    fixture.worker.normal_completion_count =
        HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY;
    CHECK(host_motor_worker_cancel_pending_filtered(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter,
              &cancelled_count) == HOST_MOTOR_WORKER_ERR_COMPLETION_FULL);
    CHECK(cancelled_count == 0U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) ==
          HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);

    fixture.worker.normal_completion_count = 0U;
    CHECK(host_motor_worker_cancel_pending(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_queue_order_and_cancel_completion_order(void)
{
    struct worker_fixture fixture;
    struct host_motor_job job;
    struct host_motor_completion completion;
    size_t index;

    CHECK(fixture_init(&fixture) == 0);
    for (index = 0U; index < HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY; ++index) {
        job = make_move_job((uint16_t)(300U + index), (int64_t)index);
        CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
              HOST_MOTOR_WORKER_OK);
    }
    CHECK(host_motor_worker_process_one(&fixture.worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == 300U);
    job = make_move_job(304U, 4);
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_OK);
    for (index = 1U; index <= HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY; ++index) {
        CHECK(host_motor_worker_process_one(&fixture.worker) ==
              HOST_MOTOR_WORKER_OK);
        CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
              HOST_MOTOR_WORKER_OK);
        CHECK(completion.sequence == (uint16_t)(300U + index));
    }

    for (index = 0U; index < HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY; ++index) {
        job = make_move_job((uint16_t)(400U + index), (int64_t)index);
        CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
              HOST_MOTOR_WORKER_OK);
    }
    CHECK(host_motor_worker_cancel_pending(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED,
              &index) == HOST_MOTOR_WORKER_OK);
    CHECK(index == HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);
    for (index = 0U; index < HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY; ++index) {
        CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
              HOST_MOTOR_WORKER_OK);
        CHECK(completion.sequence == (uint16_t)(400U + index));
        CHECK(completion.cancelled);
    }
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_initialization_and_deinitialization(void)
{
    struct host_motor_worker worker = {0};
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT] = {0};
    struct host_motor_job job = make_move_job(1U, 10);
    struct host_motor_completion completion;
    size_t cancelled_count = 0U;

    CHECK(host_motor_worker_init(NULL, axes) ==
          HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_worker_init(&worker, NULL) ==
          HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    CHECK(host_motor_worker_init(&worker, axes) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_init(&worker, axes) ==
          HOST_MOTOR_WORKER_ERR_BUSY);
    CHECK(host_motor_worker_is_idle(&worker));

    CHECK(host_motor_worker_submit(&worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_deinit(&worker) == HOST_MOTOR_WORKER_ERR_BUSY);

    CHECK(host_motor_worker_cancel_pending(
              &worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == 1U);
    CHECK(host_motor_worker_deinit(&worker) == HOST_MOTOR_WORKER_ERR_BUSY);
    CHECK(host_motor_worker_pop_completion(&worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.valid && completion.cancelled);
    CHECK(host_motor_worker_deinit(&worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_deinit(&worker) ==
          HOST_MOTOR_WORKER_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_normal_execution_and_completion(void)
{
    struct worker_fixture fixture;
    struct host_motor_job job = make_move_job(10U, 1234);
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.move_calls == 1U);
    CHECK(fixture.motor.last_position == 1234);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 0U);
    CHECK(host_motor_worker_pending_completions(&fixture.worker) == 1U);

    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.valid);
    CHECK(!completion.cancelled);
    CHECK(completion.operation == HOST_MOTOR_JOB_MOVE_RELATIVE);
    CHECK(completion.sequence == 10U);
    CHECK(completion.command == HOST_PROTOCOL_CMD_MOVE_RELATIVE);
    CHECK(completion.axis == 1U);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(!completion.target_position_valid);
    CHECK(!completion.actual_position_valid);
    CHECK(!completion.target_velocity_valid);
    CHECK(!completion.actual_velocity_valid);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_ERR_EMPTY);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_safety_priority_and_completion_priority(void)
{
    struct worker_fixture fixture;
    struct host_motor_job normal_job = make_move_job(20U, 20);
    struct host_motor_job safety_job = make_stop_job(21U);
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_worker_submit(&fixture.worker, &normal_job) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit_safety(&fixture.worker, &safety_job) ==
          HOST_MOTOR_WORKER_OK);

    CHECK(host_motor_worker_process_one(&fixture.worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.stop_calls == 1U);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(host_motor_worker_process_one(&fixture.worker) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(fixture.motor.move_calls == 1U);

    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.valid);
    CHECK(completion.operation == HOST_MOTOR_JOB_STOP);
    CHECK(completion.sequence == 21U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.operation == HOST_MOTOR_JOB_MOVE_RELATIVE);
    CHECK(completion.sequence == 20U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_queue_full_for_normal_and_safety(void)
{
    struct worker_fixture fixture;
    struct host_motor_job job;
    size_t index;

    CHECK(fixture_init(&fixture) == 0);
    for (index = 0U; index < HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY; ++index) {
        job = make_move_job((uint16_t)(30U + index), (int64_t)index);
        CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
              HOST_MOTOR_WORKER_OK);
    }
    job = make_move_job(40U, 40);
    CHECK(host_motor_worker_submit(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_ERR_QUEUE_FULL);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) ==
          HOST_MOTOR_WORKER_NORMAL_QUEUE_CAPACITY);
    CHECK(drain_worker(&fixture.worker) == 0);

    for (index = 0U; index < HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY; ++index) {
        job = make_stop_job((uint16_t)(50U + index));
        CHECK(host_motor_worker_submit_safety(&fixture.worker, &job) ==
              HOST_MOTOR_WORKER_OK);
    }
    job = make_stop_job(60U);
    CHECK(host_motor_worker_submit_safety(&fixture.worker, &job) ==
          HOST_MOTOR_WORKER_ERR_QUEUE_FULL);
    CHECK(host_motor_worker_pending_safety(&fixture.worker) ==
          HOST_MOTOR_WORKER_SAFETY_QUEUE_CAPACITY);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_cancel_pending_and_cancel_none(void)
{
    struct worker_fixture fixture;
    struct host_motor_job first = make_move_job(70U, 70);
    struct host_motor_job second = make_move_job(71U, 71);
    struct host_motor_completion completion;
    size_t cancelled_count = 123U;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(host_motor_worker_submit(&fixture.worker, &first) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &second) ==
          HOST_MOTOR_WORKER_OK);

    CHECK(host_motor_worker_cancel_pending(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_NONE,
              &cancelled_count) == HOST_MOTOR_WORKER_ERR_INVALID_ARGUMENT);
    CHECK(cancelled_count == 0U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 2U);
    CHECK(host_motor_worker_pending_completions(&fixture.worker) == 0U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_ERR_EMPTY);
    CHECK(fixture.motor.move_calls == 0U);

    CHECK(host_motor_worker_cancel_pending(
              &fixture.worker, HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
              &cancelled_count) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled_count == 2U);
    CHECK(host_motor_worker_pending_normal(&fixture.worker) == 0U);
    CHECK(host_motor_worker_pending_completions(&fixture.worker) == 2U);

    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.valid && completion.cancelled);
    CHECK(completion.cancel_reason == HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
    CHECK(completion.cancel_protocol_result ==
          HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(completion.protocol_result_valid);
    CHECK(completion.protocol_result == HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(completion.motor_result == MOTOR_ERR_BUSY);
    CHECK(completion.sequence == 70U);
    CHECK(!completion.target_position_valid);
    CHECK(!completion.actual_position_valid);
    CHECK(!completion.target_velocity_valid);
    CHECK(!completion.actual_velocity_valid);

    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) ==
          HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == 71U);
    CHECK(completion.cancelled);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_axis4_motion_filter_cancels_enable_and_velocity_only(void)
{
    struct worker_fixture fixture;
    struct host_motor_job physical = make_move_job(0x4900U, 10);
    struct host_motor_job enable = make_enable_job(0x4901U, 4U);
    struct host_motor_job velocity;
    struct host_motor_job status;
    const struct host_motor_worker_cancel_filter filter = {
        .match_axis = true, .axis = 4U, .motion_only = true
    };
    struct host_motor_completion completion;
    size_t cancelled = 0U;

    CHECK(fixture_init(&fixture) == 0);
    host_motor_job_init(&velocity);
    velocity.valid = true;
    velocity.axis = 4U;
    velocity.sequence = 0x4902U;
    velocity.operation = HOST_MOTOR_JOB_SET_VELOCITY;
    velocity.command = HOST_PROTOCOL_CMD_SET_VELOCITY;
    velocity.argument.velocity = 1200;
    host_motor_job_init(&status);
    status.valid = true;
    status.axis = 4U;
    status.sequence = 0x4903U;
    status.operation = HOST_MOTOR_JOB_GET_STATUS;
    status.command = HOST_PROTOCOL_CMD_GET_STATUS;
    status.source = HOST_MOTOR_JOB_SOURCE_STATUS;
    status.response_kind = HOST_MOTOR_JOB_RESPONSE_STATUS;
    CHECK(host_motor_worker_submit(&fixture.worker, &physical) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &enable) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &velocity) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_submit(&fixture.worker, &status) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_cancel_pending_filtered(&fixture.worker,
              HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED, &filter, &cancelled) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled == 2U && host_motor_worker_pending_normal(&fixture.worker) == 2U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.cancelled && completion.axis == 4U && completion.sequence == enable.sequence);
    CHECK(completion.operation == HOST_MOTOR_JOB_ENABLE);
    CHECK(completion.cancel_protocol_result == HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.cancelled && completion.axis == 4U && completion.sequence == velocity.sequence);
    CHECK(host_motor_worker_cancel_pending(&fixture.worker,
              HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED, &cancelled) == HOST_MOTOR_WORKER_OK);
    CHECK(cancelled == 2U);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == physical.sequence);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.sequence == status.sequence && completion.response_kind == HOST_MOTOR_JOB_RESPONSE_STATUS);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_axis4_worker_binding_and_default_not_configured(void)
{
    struct worker_fixture fixture;
    struct dc_motor dc = {0};
    struct fake_dc_output output;
    struct host_motor_job job = make_stop_job(0x4a00U);
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    CHECK(fixture.worker.dc == NULL);
    job.axis = 4U;
    CHECK(host_motor_worker_submit_safety(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.axis == 4U && completion.sequence == job.sequence);
    CHECK(completion.motor_result == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(fake_dc_init(&dc, &output) == MOTOR_OK);
    fixture.worker.dc = &dc;
    host_motor_job_init(&job);
    job.valid = true;
    job.axis = 4U;
    job.sequence = 0x4a01U;
    job.operation = HOST_MOTOR_JOB_SET_VELOCITY;
    job.command = HOST_PROTOCOL_CMD_SET_VELOCITY;
    job.argument.velocity = 1200;
    CHECK(host_motor_worker_submit(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.axis == 4U && completion.motor_result == MOTOR_OK);
    job = make_enable_job(0x4a02U, 4U);
    CHECK(host_motor_worker_submit(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.motor_result == MOTOR_OK && output.enabled && output.rpm == 1200U);
    job = make_stop_job(0x4a03U);
    job.axis = 4U;
    CHECK(host_motor_worker_submit_safety(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.motor_result == MOTOR_OK && completion.axis == 4U);
    CHECK(!output.enabled && output.rpm == 0U);
    CHECK(fixture.motor.stop_calls == 0U && fixture.motor.move_calls == 0U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

struct vehicle_worker_output {
    uint8_t direction[2];
    uint16_t duty[2];
    unsigned brakes;
};

static int vehicle_worker_apply(void *context, uint8_t channel, uint8_t direction, uint16_t duty)
{
    struct vehicle_worker_output *output = context;
    output->direction[channel] = direction;
    output->duty[channel] = duty;
    return MOTOR_OK;
}

static int vehicle_worker_brake(void *context, uint8_t channel)
{
    struct vehicle_worker_output *output = context;
    output->duty[channel] = 0;
    ++output->brakes;
    return MOTOR_OK;
}

static int test_linked_vehicle_worker_routing_and_stop(void)
{
    struct worker_fixture fixture;
    struct vehicle_drive vehicle = {0};
    struct vehicle_worker_output output = {0};
    const struct vehicle_drive_config config = {
        .configured = true, .direction_guard_ms = 100U,
        .channel = {{.invert_direction = false}, {.invert_direction = true}},
        .context = &output, .apply = vehicle_worker_apply,
        .brake = vehicle_worker_brake, .safe = vehicle_worker_brake
    };
    struct host_motor_job job;
    struct host_motor_completion completion;
    CHECK(fixture_init(&fixture) == 0);
    host_motor_job_init(&job);
    job.valid = true;
    job.axis = 0U;
    job.sequence = 0x7600U;
    job.operation = HOST_MOTOR_JOB_SET_VEHICLE;
    job.command = HOST_PROTOCOL_CMD_SET_VEHICLE;
    job.argument.dc_output.mode = 1U;
    job.argument.dc_output.duty_permille = 500U;
    CHECK(host_motor_worker_submit(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.motor_result == MOTOR_ERR_NOT_CONFIGURED);
    CHECK(vehicle_drive_init(&vehicle, &config, 0U) == MOTOR_OK);
    fixture.worker.vehicle = &vehicle;
    CHECK(host_motor_worker_submit(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.axis == 0U && completion.command == HOST_PROTOCOL_CMD_SET_VEHICLE);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(vehicle_drive_update(&vehicle, 500U) == MOTOR_OK);
    CHECK(output.duty[0] == 500U && output.duty[1] == 500U);
    CHECK(output.direction[0] != output.direction[1]);
    fixture.worker.now_ms = 500U;
    job.operation = HOST_MOTOR_JOB_GET_VEHICLE_STATUS;
    job.command = HOST_PROTOCOL_CMD_GET_VEHICLE_STATUS;
    CHECK(host_motor_worker_submit(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.motor_result == MOTOR_OK && completion.vehicle_status_valid);
    CHECK(completion.vehicle_status.applied_duty_permille == 500U);
    job.operation = HOST_MOTOR_JOB_STOP_VEHICLE;
    job.command = HOST_PROTOCOL_CMD_STOP_VEHICLE;
    CHECK(host_motor_worker_submit_safety(&fixture.worker, &job) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_process_one(&fixture.worker) == HOST_MOTOR_WORKER_OK);
    CHECK(host_motor_worker_pop_completion(&fixture.worker, &completion) == HOST_MOTOR_WORKER_OK);
    CHECK(completion.motor_result == MOTOR_OK);
    CHECK(vehicle_drive_update(&vehicle, 1000U) == MOTOR_OK);
    CHECK(output.duty[0] == 0U && output.duty[1] == 0U);
    CHECK(vehicle.output_state == VEHICLE_DRIVE_OUTPUT_BRAKE);
    CHECK(fixture.motor.stop_calls == 0U && fixture.motor.move_calls == 0U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

int main(void)
{
    CHECK(test_linked_vehicle_worker_routing_and_stop() == 0);
    CHECK(test_axis4_motion_filter_cancels_enable_and_velocity_only() == 0);
    CHECK(test_axis4_worker_binding_and_default_not_configured() == 0);
    CHECK(test_uninitialized_api_results() == 0);
    CHECK(test_initialization_and_deinitialization() == 0);
    CHECK(test_idle_includes_unconsumed_completion() == 0);
    CHECK(test_normal_execution_and_completion() == 0);
    CHECK(test_safety_priority_and_completion_priority() == 0);
    CHECK(test_queue_full_for_normal_and_safety() == 0);
    CHECK(test_cancel_pending_and_cancel_none() == 0);
    CHECK(test_cancel_by_axis_and_motion_only() == 0);
    CHECK(test_invalid_cancel_filters() == 0);
    CHECK(test_cancel_completion_capacity_precheck() == 0);
    CHECK(test_queue_order_and_cancel_completion_order() == 0);
    puts("host motor worker tests passed");
    return 0;
}
