#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_protocol.h"
#include "host_service.h"
#include "host_status_reporter.h"
#include "host_motor_executor.h"
#include "host_motor_port.h"
#include "host_motor_worker.h"
#include "test_support.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct fake_motor {
    struct motor_base base;
    unsigned init_calls;
    unsigned stop_calls;
    unsigned enable_calls;
    unsigned move_relative_calls;
    int stop_result;
    int enable_result;
    int move_relative_result;
};

static struct fake_motor *fake_motor_from_base(struct motor_base *base)
{
    return (struct fake_motor *)base;
}

static int fake_motor_init(struct motor_base *base)
{
    fake_motor_from_base(base)->init_calls++;
    return MOTOR_OK;
}

static int fake_motor_deinit(struct motor_base *base)
{
    (void)base;
    return MOTOR_OK;
}

static int fake_motor_enable(struct motor_base *base)
{
    struct fake_motor *motor = fake_motor_from_base(base);
    motor->enable_calls++;
    return motor->enable_result;
}

static int fake_motor_disable(struct motor_base *base)
{
    (void)base;
    return MOTOR_OK;
}

static int fake_motor_stop(struct motor_base *base)
{
    struct fake_motor *motor = fake_motor_from_base(base);
    motor->stop_calls++;
    return motor->stop_result;
}

static int fake_motor_move_relative(struct motor_base *base, int64_t position)
{
    struct fake_motor *motor = fake_motor_from_base(base);
    (void)position;
    motor->move_relative_calls++;
    return motor->move_relative_result;
}

static const struct motor_ops fake_motor_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE | MOTOR_CAP_STOP,
    .init = fake_motor_init,
    .deinit = fake_motor_deinit,
    .enable = fake_motor_enable,
    .disable = fake_motor_disable,
    .stop = fake_motor_stop,
};

static const struct motor_motion_ops fake_motor_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE,
    .move_relative = fake_motor_move_relative,
};

static int fake_motor_get_status(struct motor_base *base,
                                 struct motor_status *status)
{
    (void)base;
    if (status == NULL) {
        return MOTOR_ERR_INVALID;
    }
    memset(status, 0, sizeof(*status));
    return MOTOR_OK;
}

static const struct motor_feedback_ops fake_status_feedback_ops = {
    .capability_mask = MOTOR_CAP_GET_STATUS,
    .get_status = fake_motor_get_status,
};

static int fake_motor_setup_with_feedback(
    struct fake_motor *motor,
    const char *name,
    const struct motor_feedback_ops *feedback_ops)
{
    int ret;

    memset(motor, 0, sizeof(*motor));
    motor->stop_result = MOTOR_OK;
    motor->enable_result = MOTOR_OK;
    motor->move_relative_result = MOTOR_OK;

    ret = motor_base_init(&motor->base, name, &fake_motor_ops,
                          &fake_motor_motion_ops, feedback_ops, NULL);
    if (ret != MOTOR_OK) {
        return ret;
    }
    return motor_init(&motor->base);
}

static int fake_motor_setup(struct fake_motor *motor, const char *name)
{
    return fake_motor_setup_with_feedback(motor, name, NULL);
}

static int fake_motor_cleanup(struct fake_motor *motor)
{
    if (motor->base.is_constructed) {
        return motor_deinit(&motor->base);
    }
    return MOTOR_OK;
}

struct host_service_test_fixture {
    struct host_motor_worker worker;
    struct host_motor_executor executor;
    struct host_motor_sync_port sync_port;
    struct host_motor_job_port job_port;
};

static int host_service_test_fixture_deinit(
    struct host_service_test_fixture *fixture)
{
    if (fixture == NULL) {
        return -1;
    }
    if (host_motor_sync_port_deinit(&fixture->sync_port,
                                    &fixture->job_port) != HOST_MOTOR_PORT_OK) {
        return -1;
    }
    if (host_motor_executor_unbind(&fixture->executor) !=
        HOST_MOTOR_EXECUTOR_OK) {
        return -1;
    }
    if (host_motor_executor_deinit(&fixture->executor) !=
        HOST_MOTOR_EXECUTOR_OK) {
        return -1;
    }
    if (host_motor_worker_deinit(&fixture->worker) != HOST_MOTOR_WORKER_OK) {
        return -1;
    }
    return 0;
}

static int failing_port_submit(void *context,
                               const struct host_motor_job *job)
{
    (void)context;
    (void)job;
    return HOST_MOTOR_PORT_ERR_BUSY;
}

static int failing_port_submit_safety(void *context,
                                      const struct host_motor_job *job)
{
    (void)context;
    (void)job;
    return HOST_MOTOR_PORT_ERR_BUSY;
}

static int failing_port_pop_completion(
    void *context,
    struct host_motor_completion *completion)
{
    (void)context;
    (void)completion;
    return HOST_MOTOR_PORT_ERR_EMPTY;
}

static int failing_port_cancel_pending(
    void *context,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    (void)context;
    (void)reason;
    (void)filter;
    if (cancelled_count != NULL) {
        *cancelled_count = 0U;
    }
    return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
}

static const struct host_motor_job_port_ops failing_port_ops = {
    .submit = failing_port_submit,
    .submit_safety = failing_port_submit_safety,
    .pop_completion = failing_port_pop_completion,
    .cancel_pending = failing_port_cancel_pending,
};
static int host_service_test_fixture_init(
    struct host_service_test_fixture *fixture,
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    int ret;

    if (fixture == NULL || service == NULL || axes == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }

    memset(fixture, 0, sizeof(*fixture));
    ret = host_motor_worker_init(&fixture->worker, axes);
    if (ret != HOST_MOTOR_WORKER_OK) {
        return ret;
    }
    ret = host_motor_executor_init(&fixture->executor);
    if (ret != HOST_MOTOR_EXECUTOR_OK) {
        (void)host_motor_worker_deinit(&fixture->worker);
        return ret;
    }
    ret = host_motor_executor_bind(&fixture->executor, &fixture->worker);
    if (ret != HOST_MOTOR_EXECUTOR_OK) {
        (void)host_motor_executor_deinit(&fixture->executor);
        (void)host_motor_worker_deinit(&fixture->worker);
        return ret;
    }
    ret = host_motor_sync_port_init(&fixture->sync_port, &fixture->job_port,
                                    &fixture->executor);
    if (ret != HOST_MOTOR_PORT_OK) {
        (void)host_motor_executor_unbind(&fixture->executor);
        (void)host_motor_executor_deinit(&fixture->executor);
        (void)host_motor_worker_deinit(&fixture->worker);
        return ret;
    }

    ret = host_service_init(service, axes, &fixture->job_port, now_ms);
    if (ret != HOST_SERVICE_OK) {
        (void)host_service_test_fixture_deinit(fixture);
    }
    return ret;
}

static int feed_request_payload(struct host_service *service,
                               uint16_t sequence,
                               uint8_t command,
                               uint8_t axis,
                               const uint8_t *payload,
                               uint16_t payload_length,
                               uint32_t now_ms)
{
    struct host_protocol_frame request;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    int ret;

    if (payload_length > HOST_PROTOCOL_MAX_PAYLOAD ||
        (payload == NULL && payload_length != 0U)) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, axis);
    request.payload_length = payload_length;
    if (payload_length != 0U) {
        memcpy(request.payload, payload, payload_length);
    }

    ret = host_protocol_encode(&request, encoded, sizeof(encoded), &length);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    ret = host_service_feed_rx(service, encoded, length);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    return host_service_process(service, now_ms);
}

static int queue_request_payload_at(struct host_service *service,
                                     uint16_t sequence,
                                     uint8_t command,
                                     uint8_t axis,
                                     const uint8_t *payload,
                                     uint16_t payload_length,
                                     uint32_t received_at_ms)
{
    struct host_protocol_frame request;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    int ret;

    if (payload_length > HOST_PROTOCOL_MAX_PAYLOAD ||
        (payload == NULL && payload_length != 0U)) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, axis);
    request.payload_length = payload_length;
    if (payload_length != 0U) {
        memcpy(request.payload, payload, payload_length);
    }
    ret = host_protocol_encode(&request, encoded, sizeof(encoded), &length);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    return host_service_feed_rx_at(service, encoded, length, received_at_ms);
}

static int feed_request(struct host_service *service,
                        uint16_t sequence,
                        uint8_t command,
                        uint8_t axis,
                        uint32_t now_ms)
{
    return feed_request_payload(service, sequence, command, axis, NULL, 0U,
                                now_ms);
}

static int feed_move_relative(struct host_service *service,
                              uint16_t sequence,
                              uint8_t axis,
                              int64_t position,
                              uint32_t now_ms)
{
    uint8_t payload[8];

    if (host_protocol_payload_write_i64(payload, sizeof(payload), 0U,
                                        position) != HOST_PROTOCOL_OK) {
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    }
    return feed_request_payload(service, sequence,
                                HOST_PROTOCOL_CMD_MOVE_RELATIVE, axis,
                                payload, sizeof(payload), now_ms);
}

static int pop_frame(struct host_service *service,
                     struct host_protocol_frame *frame)
{
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    int ret;

    ret = host_service_pop_tx_bytes(service, encoded, sizeof(encoded), &length);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    return host_protocol_decode(encoded, length, frame);
}

static int read_result(const struct host_protocol_frame *frame,
                       uint16_t *result)
{
    return host_protocol_payload_read_u16(frame->payload,
                                          frame->payload_length, 0U, result);
}

static int expect_response(struct host_service *service,
                           uint16_t sequence,
                           uint8_t command,
                           uint8_t axis,
                           uint16_t expected_result)
{
    struct host_protocol_frame frame;
    uint16_t result = UINT16_C(0xFFFF);

    if (pop_frame(service, &frame) != HOST_PROTOCOL_OK ||
        frame.type != HOST_PROTOCOL_TYPE_RESPONSE ||
        frame.sequence != sequence || frame.command != command ||
        frame.axis != axis || read_result(&frame, &result) != HOST_PROTOCOL_OK ||
        result != expected_result) {
        return 1;
    }
    return 0;
}

static int expect_no_tx(struct host_service *service)
{
    struct host_protocol_frame frame;

    (void)frame;
    return pop_frame(service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY ? 0 : 1;
}

static void disable_periodic_status(struct host_service *service)
{
    service->status_period_ms = UINT32_MAX;
    service->next_status_ms = UINT32_C(1000000);
}

static int drain_status_frames(struct host_service *service,
                               unsigned expected_count)
{
    struct host_protocol_frame frame;
    unsigned count;

    for (count = 0U; count < expected_count; ++count) {
        if (pop_frame(service, &frame) != HOST_PROTOCOL_OK ||
            frame.type != HOST_PROTOCOL_TYPE_STATUS ||
            frame.command != HOST_PROTOCOL_CMD_GET_STATUS ||
            frame.payload_length != 40U) {
            return 1;
        }
    }
    return expect_no_tx(service);
}

static int test_existing_service_protocol_flow(void)
{
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct host_protocol_frame frame;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint16_t result = UINT16_C(0xFFFF);
    unsigned status_count;
    int ret;

    ret = host_service_test_fixture_init(&fixture, &service, axes, 0U);
    CHECK(ret == HOST_SERVICE_OK);

    /* 合法心跳只刷新租约，不产生 TX 响应。 */
    ret = feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U);
    CHECK(ret == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_ready(&service.watchdog));
    CHECK(pop_frame(&service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY);

    /* 半帧接收后再补齐，普通查询响应必须进入高优先级队列。 */
    {
        struct host_protocol_frame request;
        uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
        size_t length = 0U;

        host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 2U,
                                 HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 1U);
        CHECK(host_protocol_encode(&request, encoded, sizeof(encoded),
                                   &length) == HOST_PROTOCOL_OK);
        CHECK(host_service_feed_rx(&service, encoded, 4U) == HOST_TRANSPORT_OK);
        CHECK(host_service_process(&service, 10U) == HOST_SERVICE_OK);
        CHECK(pop_frame(&service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY);
        CHECK(host_service_feed_rx(&service, &encoded[4], length - 4U) ==
              HOST_TRANSPORT_OK);
        CHECK(host_service_process(&service, 10U) == HOST_SERVICE_OK);
        CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
        CHECK(frame.type == HOST_PROTOCOL_TYPE_RESPONSE);
        CHECK(frame.sequence == 2U);
        CHECK(frame.command == HOST_PROTOCOL_CMD_GET_DEVICE_INFO);
        CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
        CHECK(result == HOST_PROTOCOL_RESULT_OK);
    }

    /* 到 500 ms 时生成三个状态帧；状态帧的 payload 固定为 40 字节。 */
    CHECK(host_service_process(&service, 499U) == HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY);
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    for (status_count = 0U; status_count < 3U; ++status_count) {
        CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
        CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
        CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS);
        CHECK(frame.axis == (uint8_t)(status_count + 1U));
        CHECK(frame.payload_length == 40U);
        CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
        CHECK(result == HOST_PROTOCOL_RESULT_NOT_INITIALIZED);
    }
    CHECK(pop_frame(&service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY);

    /* 看门狗超时后锁存；普通心跳只恢复租约，不自动解锁。 */
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(feed_request(&service, 3U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       1001U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(drain_status_frames(&service, 3U) == 0);

    CHECK(feed_request(&service, 4U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                       1002U) == HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG);
    CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(!host_watchdog_is_latched(&service.watchdog));
    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    return 0;
}


static int test_service_rejects_invalid_and_uninitialized_axes(void)
{
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct host_protocol_frame frame;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint16_t result;

    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    /* 轴 1 未初始化；服务必须返回业务错误而不是调用不存在的电机。 */
    CHECK(feed_request(&service, 2U, HOST_PROTOCOL_CMD_ENABLE, 1U, 10U) ==
          HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_RESPONSE);
    CHECK(frame.sequence == 2U);
    CHECK(frame.command == HOST_PROTOCOL_CMD_ENABLE);
    CHECK(frame.axis == 1U);
    CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_NOT_INITIALIZED);

    /* 非法轴在协议校验层被拒绝，不进入业务分发，也不生成响应帧。 */
    CHECK(feed_request(&service, 3U, HOST_PROTOCOL_CMD_ENABLE, 4U, 20U) ==
          HOST_PROTOCOL_ERR_INVALID_AXIS);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    return 0;
}

static int test_watchdog_safety_stop_is_per_axis_and_retriggerable(void)
{
    struct fake_motor axis1;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    int ret;

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "fake-axis-1") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis3, "fake-axis-3") == MOTOR_OK);
    axis3.stop_result = MOTOR_ERR_IO;

    axes[0] = &axis1.base;
    axes[1] = NULL;
    axes[2] = &axis3.base;
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    /* 超时经安全 Job 逐轴停止；NULL 轴记为未初始化，不能短路后续轴。 */
    ret = host_service_process(&service, 500U);
    CHECK(ret == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(service.watchdog_stop_attempted);
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis3.stop_calls == 1U);
    CHECK(service.watchdog_stop_results[0] == MOTOR_OK);
    CHECK(service.watchdog_stop_results[1] == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(service.watchdog_stop_results[2] == MOTOR_ERR_IO);
    CHECK(host_service_last_error(&service) == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(drain_status_frames(&service, 3U) == 0);

    /* 普通 HEARTBEAT 只续租；锁存期间不得重复执行安全停机。 */
    CHECK(feed_request(&service, 2U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 501U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis3.stop_calls == 1U);

    /* CLEAR_WATCHDOG 仅解除锁存并清理“一次性停机”门闩。 */
    CHECK(feed_request(&service, 3U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                       502U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 3U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(host_watchdog_is_ready(&service.watchdog));
    CHECK(!service.watchdog_stop_attempted);

    /* 清除后再次失联，必须允许下一轮安全停机。 */
    CHECK(host_service_process(&service, 1001U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(axis1.stop_calls == 2U);
    CHECK(axis3.stop_calls == 2U);
    CHECK(service.watchdog_stop_results[0] == MOTOR_OK);
    CHECK(service.watchdog_stop_results[1] == MOTOR_ERR_NOT_INITIALIZED);
    CHECK(service.watchdog_stop_results[2] == MOTOR_ERR_IO);
    CHECK(drain_status_frames(&service, 3U) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_watchdog_stop_does_not_enable_or_resume_motion(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "fake-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(feed_request(&service, 2U, HOST_PROTOCOL_CMD_ENABLE, 1U, 10U) ==
          HOST_SERVICE_OK);
    CHECK(expect_response(&service, 2U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(feed_move_relative(&service, 3U, 1U, 100, 20U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 3U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(axis1.enable_calls == 1U);
    CHECK(axis1.move_relative_calls == 1U);
    CHECK(axis1.base.commanded_enabled);
    CHECK(axis1.base.motion_requested);

    /* 安全停机只停止，不自动 ENABLE、不重发运动，也不自动恢复旧运动。 */
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis1.enable_calls == 1U);
    CHECK(axis1.move_relative_calls == 1U);
    CHECK(axis1.base.commanded_enabled);
    CHECK(!axis1.base.motion_requested);
    CHECK(drain_status_frames(&service, 3U) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_timely_queued_heartbeat_does_not_false_latch(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "timestamp-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    /* The Host task runs at 500 ms, but DMA received this heartbeat at 499 ms. */
    CHECK(queue_request_payload_at(&service, 2U, HOST_PROTOCOL_CMD_HEARTBEAT,
                                   0U, NULL, 0U, 499U) == HOST_TRANSPORT_OK);
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(!host_watchdog_is_latched(&service.watchdog));
    CHECK(!service.watchdog_stop_attempted);
    CHECK(axis1.stop_calls == 0U);
    /* The periodic status report is due at 500 ms and is expected here. */
    CHECK(drain_status_frames(&service, 3U) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_expired_lease_stops_before_queued_motion(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint8_t payload[8];

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "expired-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(host_protocol_payload_write_i64(payload, sizeof(payload), 0U, 100) ==
          HOST_PROTOCOL_OK);
    CHECK(queue_request_payload_at(&service, 2U,
                                   HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                                   payload, sizeof(payload), 501U) ==
          HOST_TRANSPORT_OK);

    CHECK(host_service_process(&service, 501U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(service.watchdog_stop_attempted);
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis1.move_relative_calls == 0U);
    CHECK(expect_response(&service, 2U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED) == 0);
    CHECK(drain_status_frames(&service, 3U) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_status_port_error_preserves_watchdog_snapshot(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct host_motor_job_port port = {
        .ops = &failing_port_ops,
        .context = NULL,
    };
    struct host_protocol_frame frame;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint16_t state_valid;
    uint16_t state_flags;

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "status-port-error-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(host_service_init(&service, axes, &port, 0U) == HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    /* 状态读取入队失败时，固定状态帧仍须保留合法的看门狗有效位。 */
    CHECK(host_service_publish_status(&service, 0U) == HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS);
    CHECK(frame.axis == 1U);
    CHECK(frame.payload_length == HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE);
    state_valid = (uint16_t)frame.payload[4] |
                  ((uint16_t)frame.payload[5] << 8U);
    state_flags = (uint16_t)frame.payload[6] |
                  ((uint16_t)frame.payload[7] << 8U);
    CHECK((state_valid & HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED) != 0U);
    CHECK((state_flags & HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED) == 0U);
    CHECK(drain_status_frames(&service, 2U) == 0);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}
struct deferred_port_fixture {
    struct host_motor_job_port port;
    struct host_motor_job pending_job;
    struct host_motor_job last_job;
    bool pending_job_valid;
    bool completion_valid;
    struct host_motor_completion completion;
    struct motor_base *axes[HOST_MOTOR_JOB_AXIS_COUNT];
};

static int deferred_port_submit_common(
    void *context,
    const struct host_motor_job *job)
{
    struct deferred_port_fixture *fixture =
        (struct deferred_port_fixture *)context;

    if (fixture == NULL || job == NULL || !job->valid) {
        return HOST_MOTOR_PORT_ERR_INVALID_JOB;
    }
    if (fixture->pending_job_valid || fixture->completion_valid) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }
    fixture->pending_job = *job;
    fixture->last_job = *job;
    fixture->pending_job_valid = true;
    return HOST_MOTOR_PORT_OK;
}

static int deferred_port_submit(void *context,
                                const struct host_motor_job *job)
{
    return deferred_port_submit_common(context, job);
}

static int deferred_port_submit_safety(
    void *context,
    const struct host_motor_job *job)
{
    return deferred_port_submit_common(context, job);
}

static int deferred_port_pop_completion(
    void *context,
    struct host_motor_completion *completion)
{
    struct deferred_port_fixture *fixture =
        (struct deferred_port_fixture *)context;

    if (fixture == NULL || completion == NULL) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    if (!fixture->completion_valid) {
        return HOST_MOTOR_PORT_ERR_EMPTY;
    }
    *completion = fixture->completion;
    fixture->completion_valid = false;
    fixture->pending_job_valid = false;
    return HOST_MOTOR_PORT_OK;
}

static int deferred_port_cancel_pending(
    void *context,
    enum host_motor_job_cancel_reason reason,
    const struct host_motor_worker_cancel_filter *filter,
    size_t *cancelled_count)
{
    (void)context;
    (void)reason;
    (void)filter;
    if (cancelled_count != NULL) {
        *cancelled_count = 0U;
    }
    return HOST_MOTOR_PORT_ERR_NOT_SUPPORTED;
}

static const struct host_motor_job_port_ops deferred_port_ops = {
    .submit = deferred_port_submit,
    .submit_safety = deferred_port_submit_safety,
    .pop_completion = deferred_port_pop_completion,
    .cancel_pending = deferred_port_cancel_pending,
};

static void deferred_port_init(
    struct deferred_port_fixture *fixture,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT])
{
    memset(fixture, 0, sizeof(*fixture));
    fixture->port.ops = &deferred_port_ops;
    fixture->port.context = fixture;
    memcpy(fixture->axes, axes, sizeof(fixture->axes));
}

static int deferred_port_inject_execute(
    struct deferred_port_fixture *fixture)
{
    int ret;

    if (fixture == NULL || !fixture->last_job.valid ||
        fixture->completion_valid) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    ret = host_motor_job_execute(&fixture->last_job, fixture->axes,
                                 &fixture->completion);
    if (!fixture->completion.valid) {
        return HOST_MOTOR_PORT_ERR_EXECUTION;
    }
    fixture->completion_valid = true;
    return ret == MOTOR_OK ? HOST_MOTOR_PORT_OK : ret;
}

static int deferred_port_inject_synthetic(
    struct deferred_port_fixture *fixture)
{
    struct host_motor_completion *completion;

    if (fixture == NULL || !fixture->last_job.valid ||
        fixture->completion_valid) {
        return HOST_MOTOR_PORT_ERR_INVALID_ARGUMENT;
    }
    completion = &fixture->completion;
    host_motor_completion_init(completion);
    completion->valid = true;
    completion->response_required = fixture->last_job.response_required;
    completion->source = fixture->last_job.source;
    completion->response_kind = fixture->last_job.response_kind;
    completion->operation = fixture->last_job.operation;
    completion->sequence = fixture->last_job.sequence;
    completion->command = fixture->last_job.command;
    completion->axis = fixture->last_job.axis;
    completion->protocol_result_valid = true;
    completion->protocol_result = HOST_PROTOCOL_RESULT_OK;
    completion->motor_result = MOTOR_OK;
    fixture->completion_valid = true;
    return HOST_MOTOR_PORT_OK;
}

static int test_rx_event_budget_preserves_excess_events(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    unsigned index;

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "rx-budget-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);

    CHECK(queue_request_payload_at(&service, 1U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 0U) == HOST_SERVICE_OK);
    for (index = 0U; index < 5U; ++index) {
        CHECK(queue_request_payload_at(
                  &service, (uint16_t)(10U + index),
                  HOST_PROTOCOL_CMD_ENABLE, 1U, NULL, 0U, 0U) ==
              HOST_SERVICE_OK);
    }
    CHECK(service.transport.rx_count == 6U);

    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(service.transport.rx_count == 2U);
    CHECK(axis1.enable_calls == 3U);
    CHECK(expect_response(&service, 10U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_response(&service, 11U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_response(&service, 12U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_process(&service, 1U) == HOST_SERVICE_OK);
    CHECK(service.transport.rx_count == 0U);
    CHECK(axis1.enable_calls == 5U);
    CHECK(expect_response(&service, 13U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_response(&service, 14U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int enqueue_full_priority_response_queue(struct host_service *service)
{
    unsigned index;

    for (index = 0U; index < HOST_TRANSPORT_TX_PRIORITY_CAPACITY; ++index) {
        struct host_protocol_frame frame;

        host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE,
                                 (uint16_t)(UINT16_C(0x7000) + index),
                                 HOST_PROTOCOL_CMD_ENABLE, 1U);
        frame.payload_length = 2U;
        frame.payload[0] = (uint8_t)(HOST_PROTOCOL_RESULT_OK & 0xFFU);
        frame.payload[1] =
            (uint8_t)((HOST_PROTOCOL_RESULT_OK >> 8U) & 0xFFU);
        if (host_transport_enqueue_tx_frame(
                &service->transport, &frame,
                HOST_TRANSPORT_TX_PRIORITY_RESPONSE) != HOST_TRANSPORT_OK) {
            return 1;
        }
    }
    return 0;
}

static int prepare_full_response_capacity(
    struct host_service *service,
    struct deferred_port_fixture *port_fixture,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT])
{
    struct host_transport_queue_status queue_status;

    deferred_port_init(port_fixture, axes);
    CHECK(host_service_init(service, axes, &port_fixture->port, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(service);
    CHECK(enqueue_full_priority_response_queue(service) == 0);

    /* Fill one pending FIFO slot with a completed response while TX is full. */
    CHECK(feed_request(service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(queue_request_payload_at(service, 10U, HOST_PROTOCOL_CMD_ENABLE,
                                   1U, NULL, 0U, 0U) == HOST_SERVICE_OK);
    CHECK(host_service_process(service, 0U) == HOST_SERVICE_OK);
    CHECK(service->pending_command_valid);
    CHECK(port_fixture->pending_job_valid);
    CHECK(port_fixture->last_job.sequence == 10U);

    CHECK(deferred_port_inject_synthetic(port_fixture) == HOST_MOTOR_PORT_OK);
    CHECK(host_service_process(service, 1U) == HOST_SERVICE_OK);
    CHECK(!service->pending_command_valid);
    CHECK(service->pending_response_count == 1U);

    /* Reserve the last response slot with an outstanding command Job. */
    CHECK(queue_request_payload_at(service, 11U, HOST_PROTOCOL_CMD_ENABLE,
                                   1U, NULL, 0U, 2U) == HOST_SERVICE_OK);
    CHECK(host_service_process(service, 2U) == HOST_SERVICE_OK);
    CHECK(service->pending_command_valid);
    CHECK(service->pending_command.sequence == 11U);
    CHECK(service->pending_response_count == 1U);
    CHECK(port_fixture->pending_job_valid);
    CHECK(port_fixture->last_job.sequence == 11U);
    CHECK(host_transport_get_queue_status(&service->transport,
                                         &queue_status) == HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_priority_count ==
          HOST_TRANSPORT_TX_PRIORITY_CAPACITY);
    CHECK(queue_status.tx_priority_count + service->pending_response_count +
              (service->pending_command_valid ? 1U : 0U) ==
          HOST_TRANSPORT_TX_PRIORITY_CAPACITY +
              HOST_SERVICE_PENDING_RESPONSE_CAPACITY);
    return 0;
}

static int test_response_backpressure_preserves_fifo_head(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "response-backpressure-axis-1") ==
          MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(prepare_full_response_capacity(&service, &port_fixture, axes) == 0);

    CHECK(queue_request_payload_at(&service, 12U, HOST_PROTOCOL_CMD_ENABLE,
                                   1U, NULL, 0U, 3U) == HOST_SERVICE_OK);
    CHECK(queue_request_payload_at(&service, 13U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 3U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 3U) == HOST_SERVICE_OK);

    /* The blocked response-required head also blocks the later heartbeat. */
    CHECK(service.transport.rx_count == 2U);
    CHECK(service.pending_command_valid);
    CHECK(service.pending_command.sequence == 11U);
    CHECK(port_fixture.last_job.sequence == 11U);
    CHECK(service.pending_response_count == 1U);
    CHECK(service.watchdog.last_heartbeat_ms == 0U);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_response_backpressure_consumes_only_fifo_heartbeat(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "response-backpressure-heartbeat-axis-1") ==
          MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(prepare_full_response_capacity(&service, &port_fixture, axes) == 0);

    CHECK(queue_request_payload_at(&service, 12U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 3U) == HOST_SERVICE_OK);
    CHECK(queue_request_payload_at(&service, 13U, HOST_PROTOCOL_CMD_ENABLE,
                                   1U, NULL, 0U, 3U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 3U) == HOST_SERVICE_OK);

    /* A no-response heartbeat ahead of the blocked request may be consumed. */
    CHECK(service.transport.rx_count == 1U);
    CHECK(service.watchdog.last_heartbeat_ms == 3U);
    CHECK(service.pending_command_valid);
    CHECK(service.pending_command.sequence == 11U);
    CHECK(port_fixture.last_job.sequence == 11U);
    CHECK(service.pending_response_count == 1U);

    CHECK(host_service_process(&service, 4U) == HOST_SERVICE_OK);
    CHECK(service.transport.rx_count == 1U);
    CHECK(service.watchdog.last_heartbeat_ms == 3U);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_watchdog_partial_stop_retries_once_per_failed_axis(void)
{
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint8_t retry_axis2_mask = (uint8_t)(1U << 1U);
    uint8_t axis;

    fake_freertos_reset();
    deferred_port_init(&port_fixture, axes);
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);

    CHECK(queue_request_payload_at(&service, 1U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 0U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(service.pending_watchdog_valid);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP_ALL);
    CHECK(port_fixture.last_job.command == HOST_PROTOCOL_CMD_STOP_ALL);
    CHECK(port_fixture.last_job.source ==
          HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY);
    CHECK(!port_fixture.last_job.response_required);

    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.stop_results[0] = MOTOR_OK;
    port_fixture.completion.stop_results[1] = MOTOR_ERR_IO;
    port_fixture.completion.stop_results[2] = MOTOR_OK;
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[0] == MOTOR_OK);
    CHECK(service.watchdog_stop_results[1] == MOTOR_ERR_IO);
    CHECK(service.watchdog_stop_results[2] == MOTOR_OK);
    CHECK(service.watchdog_stop_retry_mask == retry_axis2_mask);
    CHECK(service.watchdog_stop_retry_after_ms ==
          500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS);
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 1U);
    }

    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS - 1U) ==
          HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(service.watchdog_stop_attempts[1] == 1U);

    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(service.pending_watchdog_valid);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.command == HOST_PROTOCOL_CMD_STOP);
    CHECK(port_fixture.last_job.axis == 2U);
    CHECK(port_fixture.last_job.source ==
          HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY);
    CHECK(!port_fixture.last_job.response_required);
    CHECK(service.watchdog_stop_attempts[0] == 1U);
    CHECK(service.watchdog_stop_attempts[1] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[2] == 1U);

    /* Single-axis retry completion is keyed by axis and motor_result, not
     * STOP_ALL's per-axis result array or protocol_result. */
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 2U;
    port_fixture.completion.motor_result = MOTOR_ERR_IO;
    port_fixture.completion.protocol_result_valid = true;
    port_fixture.completion.protocol_result = HOST_PROTOCOL_RESULT_OK;
    port_fixture.completion.stop_results[0] = MOTOR_ERR_NOT_IMPLEMENTED;
    port_fixture.completion.stop_results[1] = MOTOR_OK;
    port_fixture.completion.stop_results[2] = MOTOR_ERR_NOT_IMPLEMENTED;
    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[0] == MOTOR_OK);
    CHECK(service.watchdog_stop_results[1] == MOTOR_ERR_IO);
    CHECK(service.watchdog_stop_results[2] == MOTOR_OK);

    CHECK(host_service_process(&service, 700U) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(service.watchdog_stop_attempts[1] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);

    CHECK(queue_request_payload_at(&service, 2U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 701U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 701U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(service.watchdog.last_heartbeat_ms == 701U);

    CHECK(queue_request_payload_at(&service, 3U,
                                   HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                                   NULL, 0U, 702U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 702U) == HOST_SERVICE_OK);
    /* CLEAR_WATCHDOG is a Host-local state transition, not a motor Job. */
    CHECK(!service.pending_command_valid);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(expect_response(&service, 3U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                          HOST_PROTOCOL_RESULT_OK) == 0);

    CHECK(host_watchdog_is_ready(&service.watchdog));
    CHECK(!service.watchdog_stop_attempted);
    CHECK(service.watchdog_stop_retry_mask == 0U);
    CHECK(service.watchdog_stop_retry_after_ms == 0U);
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 0U);
        CHECK(service.watchdog_stop_results[axis] ==
              MOTOR_ERR_NOT_INITIALIZED);
    }
    return 0;
}

static int test_deferred_command_waits_for_completion(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "deferred-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    deferred_port_init(&port_fixture, axes);
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) ==
          HOST_SERVICE_OK);
    service.status_period_ms = UINT32_MAX;

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(feed_move_relative(&service, 2U, 1U, 100, 1U) == HOST_SERVICE_OK);
    CHECK(axis1.move_relative_calls == 0U);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(service.pending_command_valid);

    CHECK(deferred_port_inject_execute(&port_fixture) == HOST_MOTOR_PORT_OK);
    CHECK(axis1.move_relative_calls == 1U);
    CHECK(host_service_process(&service, 2U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 2U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(!service.pending_command_valid);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_deferred_completion_is_drained_before_next_request(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "deferred-order-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    deferred_port_init(&port_fixture, axes);
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) ==
          HOST_SERVICE_OK);
    service.status_period_ms = UINT32_MAX;

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(feed_move_relative(&service, 20U, 1U, 100, 1U) == HOST_SERVICE_OK);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);

    /*
     * Completion 20 is already available but has not been consumed. The
     * service must drain it before accepting request 21; otherwise the
     * pending slot would incorrectly make the second request BUSY.
     */
    CHECK(feed_move_relative(&service, 21U, 1U, 200, 2U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 20U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(service.pending_command_valid);
    CHECK(port_fixture.last_job.sequence == 21U);
    CHECK(axis1.move_relative_calls == 0U);

    CHECK(deferred_port_inject_execute(&port_fixture) == HOST_MOTOR_PORT_OK);
    CHECK(host_service_process(&service, 3U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 21U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(axis1.move_relative_calls == 1U);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_deferred_completion_identity_mismatch_is_not_accepted(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "identity-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    deferred_port_init(&port_fixture, axes);
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) ==
          HOST_SERVICE_OK);
    service.status_period_ms = UINT32_MAX;

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(feed_move_relative(&service, 10U, 1U, 50, 1U) == HOST_SERVICE_OK);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.sequence = 11U;
    CHECK(host_service_process(&service, 2U) == HOST_SERVICE_ERR_COMPLETION);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(service.pending_command_valid);
    CHECK(axis1.move_relative_calls == 0U);

    CHECK(deferred_port_inject_execute(&port_fixture) == HOST_MOTOR_PORT_OK);
    CHECK(host_service_process(&service, 3U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 10U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_deferred_status_completion_is_status_frame(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct host_protocol_frame frame;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup_with_feedback(&axis1, "deferred-status-axis-1",
                                       &fake_status_feedback_ops) == MOTOR_OK);
    axes[0] = &axis1.base;
    deferred_port_init(&port_fixture, axes);
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) ==
          HOST_SERVICE_OK);
    service.status_period_ms = UINT32_MAX;
    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);

    CHECK(host_service_publish_status(&service, 1U) == HOST_SERVICE_OK);
    /* 手动发布会重算下一次周期；测试中显式禁止后续周期，避免 UINT32 溢出被解释为到期。 */
    service.next_status_ms = UINT32_C(1000000);
    /* 轴 2、3 因共享过渡端口忙而先得到固定失败状态帧。 */
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(frame.axis == 2U);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(frame.axis == 3U);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(port_fixture.pending_job_valid);

    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    CHECK(host_service_process(&service, 2U) == HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS);
    CHECK(frame.axis == 1U);
    CHECK(frame.payload_length == HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}
int main(void)
{
    CHECK(test_existing_service_protocol_flow() == 0);
    CHECK(test_service_rejects_invalid_and_uninitialized_axes() == 0);
    CHECK(test_watchdog_safety_stop_is_per_axis_and_retriggerable() == 0);
    CHECK(test_watchdog_stop_does_not_enable_or_resume_motion() == 0);
    CHECK(test_rx_event_budget_preserves_excess_events() == 0);
    CHECK(test_response_backpressure_preserves_fifo_head() == 0);
    CHECK(test_response_backpressure_consumes_only_fifo_heartbeat() == 0);
    CHECK(test_watchdog_partial_stop_retries_once_per_failed_axis() == 0);
    CHECK(test_timely_queued_heartbeat_does_not_false_latch() == 0);
    CHECK(test_expired_lease_stops_before_queued_motion() == 0);
    CHECK(test_status_port_error_preserves_watchdog_snapshot() == 0);
    CHECK(test_deferred_command_waits_for_completion() == 0);
    CHECK(test_deferred_completion_is_drained_before_next_request() == 0);
    CHECK(test_deferred_completion_identity_mismatch_is_not_accepted() == 0);
    CHECK(test_deferred_status_completion_is_status_frame() == 0);
    puts("host_service tests passed");
    return 0;
}

