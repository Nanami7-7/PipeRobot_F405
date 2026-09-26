#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "host_motor_async_port.h"
#include "host_motor_job.h"
#include "host_motor_port.h"
#include "host_protocol.h"
#include "motor_base.h"
#include "test_support.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

/*
 * The async port is a FreeRTOS-facing adapter.  Keep this test self-contained
 * by providing a tiny FIFO implementation for the host test target.  The
 * production port still owns all scheduling semantics; this FIFO only models
 * the queue primitives used by the adapter.
 */
struct test_queue {
    UBaseType_t length;
    UBaseType_t item_size;
    UBaseType_t head;
    UBaseType_t tail;
    UBaseType_t count;
    uint8_t *storage;
};

QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t item_size)
{
    struct test_queue *queue;

    if (length == 0U || item_size == 0U) {
        return NULL;
    }
    queue = (struct test_queue *)calloc(1U, sizeof(*queue));
    if (queue == NULL) {
        return NULL;
    }
    queue->storage = (uint8_t *)calloc((size_t)length, (size_t)item_size);
    if (queue->storage == NULL) {
        free(queue);
        return NULL;
    }
    queue->length = length;
    queue->item_size = item_size;
    return queue;
}

BaseType_t xQueueSend(
    QueueHandle_t handle,
    const void *item,
    TickType_t ticks_to_wait)
{
    struct test_queue *queue = (struct test_queue *)handle;

    (void)ticks_to_wait;
    if (queue == NULL || item == NULL || queue->count >= queue->length) {
        return pdFALSE;
    }
    memcpy(queue->storage +
               (size_t)queue->tail * (size_t)queue->item_size,
           item,
           (size_t)queue->item_size);
    queue->tail = (queue->tail + 1U) % queue->length;
    ++queue->count;
    return pdPASS;
}

BaseType_t xQueueReceive(
    QueueHandle_t handle,
    void *item,
    TickType_t ticks_to_wait)
{
    struct test_queue *queue = (struct test_queue *)handle;

    (void)ticks_to_wait;
    if (queue == NULL || item == NULL || queue->count == 0U) {
        return pdFALSE;
    }
    memcpy(item,
           queue->storage +
               (size_t)queue->head * (size_t)queue->item_size,
           (size_t)queue->item_size);
    queue->head = (queue->head + 1U) % queue->length;
    --queue->count;
    return pdPASS;
}

UBaseType_t uxQueueMessagesWaiting(QueueHandle_t handle)
{
    const struct test_queue *queue = (const struct test_queue *)handle;

    return queue == NULL ? 0U : queue->count;
}

void vQueueDelete(QueueHandle_t handle)
{
    struct test_queue *queue = (struct test_queue *)handle;

    if (queue != NULL) {
        free(queue->storage);
        free(queue);
    }
}

struct fake_motor {
    struct motor_base base;
    int move_result;
    int stop_result;
    unsigned move_calls;
    unsigned stop_calls;
    char events[32];
    size_t event_count;
};

struct async_fixture {
    struct fake_motor motor;
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
    struct host_motor_async_port async_port;
};

static struct fake_motor *fake_from_base(struct motor_base *base)
{
    return (struct fake_motor *)base;
}

static void record_event(struct fake_motor *motor, char event)
{
    if (motor->event_count < sizeof(motor->events)) {
        motor->events[motor->event_count++] = event;
    }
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

static int fake_move_relative(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_from_base(base);

    (void)position;
    ++motor->move_calls;
    record_event(motor, 'M');
    return motor->move_result;
}

static int fake_stop(struct motor_base *base)
{
    struct fake_motor *motor = fake_from_base(base);

    ++motor->stop_calls;
    record_event(motor, 'S');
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

static int fixture_init(struct async_fixture *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    fake_freertos_reset();

    fixture->motor.move_result = MOTOR_OK;
    fixture->motor.stop_result = MOTOR_OK;
    /* Map all logical axes to the same fake object so STOP_ALL can verify
     * that it attempts every axis without adding three identical fixtures. */
    for (size_t axis = 0U; axis < HOST_MOTOR_JOB_AXIS_COUNT; ++axis) {
        fixture->axes[axis] = &fixture->motor.base;
    }

    CHECK(motor_base_init(&fixture->motor.base,
                          "async-port-test-axis",
                          &fake_motor_ops,
                          &fake_motor_motion_ops,
                          NULL,
                          NULL) == MOTOR_OK);
    CHECK(motor_init(&fixture->motor.base) == MOTOR_OK);
    CHECK(host_motor_async_port_init(&fixture->async_port, fixture->axes) ==
          HOST_MOTOR_PORT_OK);
    CHECK(host_motor_async_port_is_initialized(&fixture->async_port));
    return 0;
}

static int fixture_deinit(struct async_fixture *fixture)
{
    CHECK(host_motor_async_port_deinit(&fixture->async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(!host_motor_async_port_is_initialized(&fixture->async_port));
    CHECK(motor_deinit(&fixture->motor.base) == MOTOR_OK);
    return 0;
}

static struct host_motor_job make_move_job(uint16_t sequence)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_MOVE_RELATIVE;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_MOVE_RELATIVE;
    job.axis = 1U;
    job.argument.position = (int64_t)sequence;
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

static int submit_normal(
    struct async_fixture *fixture,
    const struct host_motor_job *job)
{
    return host_motor_job_port_submit(&fixture->async_port.port, job);
}

static int submit_safety(
    struct async_fixture *fixture,
    const struct host_motor_job *job)
{
    return host_motor_job_port_submit_safety(&fixture->async_port.port, job);
}

static int pop_completion(
    struct async_fixture *fixture,
    struct host_motor_completion *completion)
{
    return host_motor_job_port_pop_completion(&fixture->async_port.port,
                                               completion);
}

static int assert_cancelled_completion(
    const struct host_motor_completion *completion,
    const struct host_motor_job *job);

static int test_safety_priority_and_completion_identity(void)
{
    struct async_fixture fixture;
    struct host_motor_job normal_job;
    struct host_motor_job safety_job;
    struct host_motor_completion completion;
    bool normal_cancelled_seen = false;
    bool safety_seen = false;
    unsigned completion_count = 0U;

    CHECK(fixture_init(&fixture) == 0);
    normal_job = make_move_job(0x1001U);
    safety_job = make_stop_job(0x2001U);

    CHECK(submit_normal(&fixture, &normal_job) == HOST_MOTOR_PORT_OK);
    CHECK(submit_safety(&fixture, &safety_job) == HOST_MOTOR_PORT_OK);

    /* STOP 的提交会先取消仍排队的普通运动，再由安全队列执行 STOP。
     * 两类 Completion 的入队顺序属于实现细节，必须按序号匹配。 */
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.stop_calls == 1U);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture.motor.event_count == 1U);
    CHECK(fixture.motor.events[0] == 'S');

    while (pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK) {
        ++completion_count;
        if (completion.sequence == safety_job.sequence) {
            CHECK(!completion.cancelled);
            CHECK(completion.valid);
            CHECK(completion.operation == safety_job.operation);
            CHECK(completion.command == safety_job.command);
            CHECK(completion.axis == safety_job.axis);
            CHECK(completion.motor_result == MOTOR_OK);
            safety_seen = true;
        } else if (completion.sequence == normal_job.sequence) {
            CHECK(assert_cancelled_completion(&completion, &normal_job) == 0);
            normal_cancelled_seen = true;
        } else {
            CHECK(0 && "unexpected completion identity");
        }
    }

    CHECK(completion_count == 2U);
    CHECK(safety_seen);
    CHECK(normal_cancelled_seen);
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_ERR_EMPTY);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_normal_capacity_and_no_loss(void)
{
    struct async_fixture fixture;
    struct host_motor_job jobs[HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY];
    struct host_motor_completion completion;
    size_t index;

    CHECK(fixture_init(&fixture) == 0);
    for (index = 0U; index < HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY; ++index) {
        jobs[index] = make_move_job((uint16_t)(0x3000U + index));
        CHECK(submit_normal(&fixture, &jobs[index]) == HOST_MOTOR_PORT_OK);
    }

    CHECK(submit_normal(&fixture, &jobs[0]) ==
          HOST_MOTOR_PORT_ERR_QUEUE_FULL);

    for (index = 0U; index < HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY; ++index) {
        CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
              HOST_MOTOR_PORT_OK);
        CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
        CHECK(completion.valid);
        CHECK(completion.sequence == jobs[index].sequence);
        CHECK(completion.command == jobs[index].command);
        CHECK(completion.axis == jobs[index].axis);
        CHECK(completion.motor_result == MOTOR_OK);
    }
    CHECK(fixture.motor.move_calls ==
          HOST_MOTOR_ASYNC_NORMAL_QUEUE_CAPACITY);
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_ERR_EMPTY);
    CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_ERR_EMPTY);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_execution_failure_still_publishes_completion(void)
{
    struct async_fixture fixture;
    struct host_motor_job job;
    struct host_motor_completion completion;
    int process_result;

    CHECK(fixture_init(&fixture) == 0);
    fixture.motor.move_result = MOTOR_ERR_IO;
    job = make_move_job(0x4001U);

    CHECK(submit_normal(&fixture, &job) == HOST_MOTOR_PORT_OK);
    process_result = host_motor_async_port_process_one(&fixture.async_port);
    CHECK(process_result == HOST_MOTOR_PORT_OK ||
          process_result == HOST_MOTOR_PORT_ERR_EXECUTION);
    CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(completion.sequence == job.sequence);
    CHECK(completion.command == job.command);
    CHECK(completion.axis == job.axis);
    CHECK(completion.motor_result == MOTOR_ERR_IO);

    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_deinit_refuses_pending_work_and_completion(void)
{
    struct async_fixture fixture;
    struct host_motor_job job;
    struct host_motor_completion completion;

    CHECK(fixture_init(&fixture) == 0);
    job = make_move_job(0x5001U);
    CHECK(submit_normal(&fixture, &job) == HOST_MOTOR_PORT_OK);
    CHECK(host_motor_async_port_deinit(&fixture.async_port) ==
          HOST_MOTOR_PORT_ERR_BUSY);

    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(host_motor_async_port_deinit(&fixture.async_port) ==
          HOST_MOTOR_PORT_ERR_BUSY);
    CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(completion.sequence == job.sequence);
    CHECK(host_motor_async_port_deinit(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(motor_deinit(&fixture.motor.base) == MOTOR_OK);
    return 0;
}

static struct host_motor_job make_stop_all_job(uint16_t sequence)
{
    struct host_motor_job job;

    host_motor_job_init(&job);
    job.valid = true;
    job.operation = HOST_MOTOR_JOB_STOP_ALL;
    job.sequence = sequence;
    job.command = HOST_PROTOCOL_CMD_STOP_ALL;
    job.axis = 0U;
    return job;
}

static struct host_motor_worker_cancel_filter make_motion_filter(void)
{
    struct host_motor_worker_cancel_filter filter;

    memset(&filter, 0, sizeof(filter));
    filter.motion_only = true;
    return filter;
}

static int assert_cancelled_completion(
    const struct host_motor_completion *completion,
    const struct host_motor_job *job)
{
    CHECK(completion != NULL);
    CHECK(job != NULL);
    CHECK(completion->valid);
    CHECK(completion->cancelled);
    CHECK(completion->cancel_reason ==
          HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED);
    CHECK(completion->cancel_protocol_result ==
          HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(completion->protocol_result_valid);
    CHECK(completion->protocol_result ==
          HOST_PROTOCOL_RESULT_COMMAND_CANCELLED);
    CHECK(completion->motor_result == MOTOR_ERR_BUSY);
    CHECK(completion->operation == job->operation);
    CHECK(completion->sequence == job->sequence);
    CHECK(completion->command == job->command);
    CHECK(completion->axis == job->axis);
    return 0;
}

static int test_stop_submission_cancels_queued_motion(void)
{
    struct async_fixture fixture;
    struct host_motor_job move_one;
    struct host_motor_job move_two;
    struct host_motor_job stop_job;
    struct host_motor_completion completion;
    bool stop_seen = false;
    bool move_one_seen = false;
    bool move_two_seen = false;
    unsigned index;

    CHECK(fixture_init(&fixture) == 0);
    move_one = make_move_job(0x6101U);
    move_two = make_move_job(0x6102U);
    stop_job = make_stop_job(0x6103U);

    CHECK(submit_normal(&fixture, &move_one) == HOST_MOTOR_PORT_OK);
    CHECK(submit_normal(&fixture, &move_two) == HOST_MOTOR_PORT_OK);
    CHECK(submit_safety(&fixture, &stop_job) == HOST_MOTOR_PORT_OK);

    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.stop_calls == 1U);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture.motor.event_count >= 1U);
    CHECK(fixture.motor.events[0] == 'S');

    for (index = 0U; index < 3U; ++index) {
        CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
        if (completion.sequence == stop_job.sequence) {
            CHECK(!completion.cancelled);
            CHECK(completion.operation == stop_job.operation);
            CHECK(completion.command == stop_job.command);
            CHECK(completion.axis == stop_job.axis);
            stop_seen = true;
        } else if (completion.sequence == move_one.sequence) {
            CHECK(assert_cancelled_completion(&completion, &move_one) == 0);
            move_one_seen = true;
        } else if (completion.sequence == move_two.sequence) {
            CHECK(assert_cancelled_completion(&completion, &move_two) == 0);
            move_two_seen = true;
        } else {
            CHECK(0 && "unexpected completion identity");
        }
    }

    CHECK(stop_seen);
    CHECK(move_one_seen);
    CHECK(move_two_seen);
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_ERR_EMPTY);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_stop_all_submission_cancels_all_queued_motion(void)
{
    struct async_fixture fixture;
    struct host_motor_job move_one;
    struct host_motor_job move_two;
    struct host_motor_job stop_all_job;
    struct host_motor_completion completion;
    bool stop_all_seen = false;
    bool move_one_seen = false;
    bool move_two_seen = false;
    unsigned index;

    CHECK(fixture_init(&fixture) == 0);
    move_one = make_move_job(0x6201U);
    move_two = make_move_job(0x6202U);
    move_two.axis = 2U;
    stop_all_job = make_stop_all_job(0x6203U);

    CHECK(submit_normal(&fixture, &move_one) == HOST_MOTOR_PORT_OK);
    CHECK(submit_normal(&fixture, &move_two) == HOST_MOTOR_PORT_OK);
    CHECK(submit_safety(&fixture, &stop_all_job) == HOST_MOTOR_PORT_OK);

    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.stop_calls == HOST_MOTOR_JOB_AXIS_COUNT);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture.motor.event_count >= HOST_MOTOR_JOB_AXIS_COUNT);
    CHECK(fixture.motor.events[0] == 'S');

    for (index = 0U; index < 3U; ++index) {
        CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
        if (completion.sequence == stop_all_job.sequence) {
            CHECK(!completion.cancelled);
            CHECK(completion.operation == stop_all_job.operation);
            CHECK(completion.command == stop_all_job.command);
            CHECK(completion.axis == stop_all_job.axis);
            stop_all_seen = true;
        } else if (completion.sequence == move_one.sequence) {
            CHECK(assert_cancelled_completion(&completion, &move_one) == 0);
            move_one_seen = true;
        } else if (completion.sequence == move_two.sequence) {
            CHECK(assert_cancelled_completion(&completion, &move_two) == 0);
            move_two_seen = true;
        } else {
            CHECK(0 && "unexpected completion identity");
        }
    }

    CHECK(stop_all_seen);
    CHECK(move_one_seen);
    CHECK(move_two_seen);
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_ERR_EMPTY);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_cancel_while_executing_returns_busy_and_safety_wins(void)
{
    struct async_fixture fixture;
    struct host_motor_job normal_job;
    struct host_motor_job safety_job;
    struct host_motor_completion completion;
    struct host_motor_worker_cancel_filter filter;
    size_t cancelled_count = SIZE_MAX;
    bool safety_seen = false;
    int ret;

    CHECK(fixture_init(&fixture) == 0);
    normal_job = make_move_job(0x6301U);
    safety_job = make_stop_job(0x6302U);
    filter = make_motion_filter();

    CHECK(submit_normal(&fixture, &normal_job) == HOST_MOTOR_PORT_OK);

    /* 模拟 MotorControlTask 正在执行同步 Modbus 事务。取消接口只能
     * 报 BUSY，不能绕过 Worker 直接改动其队列。 */
    fixture.async_port.executing = true;
    ret = host_motor_job_port_cancel_pending(
        &fixture.async_port.port,
        HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
        &filter,
        &cancelled_count);
    CHECK(ret == HOST_MOTOR_PORT_ERR_BUSY);
    CHECK(cancelled_count == 0U);

    /* 安全 Job 仍可进入高优先级队列；清除模拟的在途标记后，下一笔
     * process_one 必须先执行 STOP，而不是先执行原来的 MOVE。 */
    CHECK(submit_safety(&fixture, &safety_job) == HOST_MOTOR_PORT_OK);
    fixture.async_port.executing = false;
    ret = host_motor_async_port_process_one(&fixture.async_port);
    CHECK(ret == HOST_MOTOR_PORT_OK || ret == HOST_MOTOR_PORT_ERR_EXECUTION);
    CHECK(fixture.motor.stop_calls == 1U);
    CHECK(fixture.motor.move_calls == 0U);
    CHECK(fixture.motor.event_count >= 1U);
    CHECK(fixture.motor.events[0] == 'S');

    while ((ret = pop_completion(&fixture, &completion)) ==
           HOST_MOTOR_PORT_OK) {
        if (completion.sequence == safety_job.sequence) {
            CHECK(!completion.cancelled);
            CHECK(completion.operation == safety_job.operation);
            safety_seen = true;
        } else if (completion.sequence == normal_job.sequence) {
            CHECK(assert_cancelled_completion(&completion, &normal_job) == 0);
        } else {
            CHECK(0 && "unexpected completion identity");
        }
    }
    CHECK(ret == HOST_MOTOR_PORT_ERR_EMPTY);
    CHECK(safety_seen);

    /* 若实现把在途期间的取消延迟到安全事务完成后，下一轮也只能得到
     * 原 Job 的取消 Completion；若实现仅保证安全优先，则普通 Job 也可
     * 在 STOP 之后执行，但绝不能出现在 STOP 之前。 */
    ret = host_motor_async_port_process_one(&fixture.async_port);
    if (ret == HOST_MOTOR_PORT_OK || ret == HOST_MOTOR_PORT_ERR_EXECUTION) {
        CHECK(fixture.motor.event_count >= 1U);
        CHECK(fixture.motor.events[0] == 'S');
    } else {
        CHECK(ret == HOST_MOTOR_PORT_ERR_EMPTY);
    }

    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_completion_capacity_shortage_does_not_drop_jobs(void)
{
    struct async_fixture fixture;
    struct host_motor_job fill_job;
    struct host_motor_job pending_one;
    struct host_motor_job pending_two;
    struct host_motor_completion completion;
    struct host_motor_worker_cancel_filter filter;
    size_t cancelled_count = SIZE_MAX;
    size_t index;
    unsigned moves_before;
    int ret;

    CHECK(fixture_init(&fixture) == 0);

    /* Fill the completion queue without consuming it.  The next two queued
     * motions require two cancellation Completions, while the port only has
     * its single overflow slot available. */
    for (index = 0U;
         index < HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY;
         ++index) {
        fill_job = make_move_job((uint16_t)(0x6400U + index));
        CHECK(submit_normal(&fixture, &fill_job) == HOST_MOTOR_PORT_OK);
        CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
              HOST_MOTOR_PORT_OK);
    }
    CHECK(uxQueueMessagesWaiting(fixture.async_port.completion_queue) ==
          HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY);

    pending_one = make_move_job(0x6501U);
    pending_two = make_move_job(0x6502U);
    CHECK(submit_normal(&fixture, &pending_one) == HOST_MOTOR_PORT_OK);
    CHECK(submit_normal(&fixture, &pending_two) == HOST_MOTOR_PORT_OK);
    filter = make_motion_filter();

    ret = host_motor_job_port_cancel_pending(
        &fixture.async_port.port,
        HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
        &filter,
        &cancelled_count);
    CHECK(ret == HOST_MOTOR_PORT_ERR_COMPLETION_FULL);
    CHECK(cancelled_count == 0U);

    /* Drain the old Completions, then prove both accepted Jobs are still
     * executable.  A capacity error must not silently delete either Job. */
    for (index = 0U;
         index < HOST_MOTOR_ASYNC_COMPLETION_QUEUE_CAPACITY;
         ++index) {
        CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
        CHECK(completion.valid);
        CHECK(!completion.cancelled);
    }

    moves_before = fixture.motor.move_calls;
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(host_motor_async_port_process_one(&fixture.async_port) ==
          HOST_MOTOR_PORT_OK);
    CHECK(fixture.motor.move_calls == moves_before + 2U);

    CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(!completion.cancelled);
    CHECK(completion.sequence == pending_one.sequence);
    CHECK(pop_completion(&fixture, &completion) == HOST_MOTOR_PORT_OK);
    CHECK(completion.valid);
    CHECK(!completion.cancelled);
    CHECK(completion.sequence == pending_two.sequence);

    CHECK(fixture_deinit(&fixture) == 0);
    return 0;
}

int main(void)
{
    CHECK(test_safety_priority_and_completion_identity() == 0);
    CHECK(test_normal_capacity_and_no_loss() == 0);
    CHECK(test_execution_failure_still_publishes_completion() == 0);
    CHECK(test_deinit_refuses_pending_work_and_completion() == 0);
    CHECK(test_stop_submission_cancels_queued_motion() == 0);
    CHECK(test_stop_all_submission_cancels_all_queued_motion() == 0);
    CHECK(test_cancel_while_executing_returns_busy_and_safety_wins() == 0);
    CHECK(test_completion_capacity_shortage_does_not_drop_jobs() == 0);
    puts("host motor async port tests passed");
    return 0;
}
