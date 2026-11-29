#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "aux_io.h"
#include "diagnostics.h"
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

_Static_assert(HOST_SERVICE_RX_EVENT_BUDGET == 4U,
               "host RX event budget must not exceed four events");
_Static_assert(HOST_SERVICE_PENDING_RESPONSE_CAPACITY == 2U,
               "host response reservation capacity must remain two slots");
_Static_assert(HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS == 2U,
               "watchdog STOP attempts must remain initial plus one retry");
_Static_assert(HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS == UINT32_C(100),
               "watchdog STOP retry delay must remain 100 ms");
_Static_assert(HOST_SERVICE_FAULT_STOP_MAX_ATTEMPTS == 2U,
               "fault STOP attempts must remain initial plus one retry");
_Static_assert(HOST_SERVICE_FAULT_STOP_RETRY_DELAY_MS == UINT32_C(100),
               "fault STOP retry delay must remain 100 ms");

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
    unsigned init_calls;
    unsigned stop_calls;
    unsigned enable_calls;
    unsigned move_relative_calls;
    unsigned status_calls;
    int stop_result;
    int enable_result;
    int move_relative_result;
    int status_result;
    bool status_override;
    struct motor_status status;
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
    struct fake_motor *motor = fake_motor_from_base(base);

    if (status == NULL) {
        return MOTOR_ERR_INVALID;
    }
    motor->status_calls++;
    memset(status, 0, sizeof(*status));
    if (motor->status_result != MOTOR_OK) {
        return motor->status_result;
    }
    if (motor->status_override) {
        *status = motor->status;
    }
    return motor->status_result;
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
    motor->status_result = MOTOR_OK;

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
    struct dc_motor dc;
    struct fake_dc_output dc_output;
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
static int host_service_test_fixture_init_dc(
    struct host_service_test_fixture *fixture,
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms,
    bool with_dc)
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
    if (with_dc) {
        ret = fake_dc_init(&fixture->dc, &fixture->dc_output);
        if (ret != MOTOR_OK) {
            (void)host_motor_worker_deinit(&fixture->worker);
            return ret;
        }
        fixture->worker.dc = &fixture->dc;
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
    if (ret == HOST_SERVICE_OK && with_dc) {
        ret = host_service_attach_dc_motor(service, &fixture->dc);
    }
    if (ret != HOST_SERVICE_OK) {
        (void)host_service_test_fixture_deinit(fixture);
    }
    return ret;
}

static int host_service_test_fixture_init(
    struct host_service_test_fixture *fixture,
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    return host_service_test_fixture_init_dc(fixture, service, axes, now_ms, true);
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

static int expect_rx_request_at(struct host_service *service,
                                  size_t offset,
                                  uint16_t sequence,
                                  uint8_t command)
{
    struct host_transport_rx_event event;

    if (host_transport_peek_rx_event(&service->transport, offset, &event) !=
            HOST_TRANSPORT_OK ||
        event.frame.type != HOST_PROTOCOL_TYPE_REQUEST ||
        event.frame.sequence != sequence || event.frame.command != command) {
        return 1;
    }
    return 0;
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
            frame.axis < 1U || frame.axis > 4U ||
            frame.payload_length != (frame.axis == 4U ? 28U : 40U)) {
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

    /* At 500 ms: three 40-byte motor reports and one 28-byte DC report. */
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
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS && frame.axis == 4U);
    CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS && frame.payload_length == 28U);
    CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(pop_frame(&service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY);

    /* 看门狗超时后锁存；普通心跳只恢复租约，不自动解锁。 */
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(feed_request(&service, 3U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       1001U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(drain_status_frames(&service, 4U) == 0);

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
    uint8_t velocity_payload[4];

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

    /* 逻辑轴 4 的 DC 命令合法；先设定目标再 ENABLE，GET_STATUS/位移命令仍由协议层拒绝。 */
    CHECK(host_protocol_payload_write_i32(velocity_payload, sizeof(velocity_payload),
                                          0U, 1200) == HOST_PROTOCOL_OK);
    CHECK(feed_request_payload(&service, 3U, HOST_PROTOCOL_CMD_SET_VELOCITY, 4U,
                               velocity_payload, sizeof(velocity_payload), 20U) ==
          HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_RESPONSE && frame.axis == 4U);
    CHECK(frame.command == HOST_PROTOCOL_CMD_SET_VELOCITY);
    CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(feed_request(&service, 4U, HOST_PROTOCOL_CMD_ENABLE, 4U, 21U) ==
          HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_RESPONSE && frame.axis == 4U);
    CHECK(frame.command == HOST_PROTOCOL_CMD_ENABLE);
    CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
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
    CHECK(drain_status_frames(&service, 4U) == 0);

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
    CHECK(drain_status_frames(&service, 4U) == 0);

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
    CHECK(drain_status_frames(&service, 4U) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

struct host_aux_gpio_probe {
    bool level;
    unsigned writes;
};

static int host_aux_gpio_probe_write(void *context, bool level)
{
    struct host_aux_gpio_probe *probe =
        (struct host_aux_gpio_probe *)context;

    if (probe == NULL) {
        return -1;
    }
    probe->level = level;
    ++probe->writes;
    return AUX_IO_OK;
}

struct host_diagnostic_flash {
    uint8_t bytes[DIAGNOSTICS_STORAGE_REQUIRED_SIZE];
};

static int host_diagnostic_flash_read(void *context,
                                      uint32_t address,
                                      void *data,
                                      size_t length)
{
    struct host_diagnostic_flash *flash =
        (struct host_diagnostic_flash *)context;

    if (flash == NULL || data == NULL ||
        (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memcpy(data, &flash->bytes[address], length);
    return 0;
}

static int host_diagnostic_flash_write(void *context,
                                       uint32_t address,
                                       const void *data,
                                       size_t length)
{
    struct host_diagnostic_flash *flash =
        (struct host_diagnostic_flash *)context;
    const uint8_t *source = (const uint8_t *)data;
    size_t index;

    if (flash == NULL || data == NULL ||
        (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    for (index = 0U; index < length; ++index) {
        flash->bytes[address + index] &= source[index];
    }
    return 0;
}

static int host_diagnostic_flash_erase(void *context,
                                       uint32_t address,
                                       size_t length)
{
    struct host_diagnostic_flash *flash =
        (struct host_diagnostic_flash *)context;

    if (flash == NULL || (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memset(&flash->bytes[address], UINT8_C(0xFF), length);
    return 0;
}

static const struct diagnostics_storage_ops host_diagnostic_flash_ops = {
    .read = host_diagnostic_flash_read,
    .write = host_diagnostic_flash_write,
    .erase = host_diagnostic_flash_erase,
};

static int test_prefault_sampling_ring_and_freeze(void)
{
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct aux_io aux = {0};
    struct diagnostics_prefault_sample samples[DIAGNOSTICS_PREFAULT_CAPACITY];
    struct diagnostics_prefault_sample frozen[DIAGNOSTICS_PREFAULT_CAPACITY];
    size_t count;
    size_t frozen_count;
    unsigned index;

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(aux_io_init(&aux, NULL) == AUX_IO_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);
    service.watchdog.timeout_ms = UINT32_MAX;
    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(diagnostics_prefault_count(&service.prefault_history) == 1U);
    {
        struct diagnostics_prefault_sample initial = {0};
        size_t initial_count = 0U;

        CHECK(host_service_read_prefault_snapshot(
                  &service, &initial, 1U, &initial_count) ==
              DIAGNOSTICS_PREFAULT_OK);
        CHECK(initial_count == 1U);
        CHECK((initial.valid_fields &
               DIAGNOSTICS_PREFAULT_VALID_WATCHDOG) != 0U);
        CHECK((initial.valid_fields &
               DIAGNOSTICS_PREFAULT_VALID_TASK_HEALTH) != 0U);
        CHECK((initial.valid_fields &
               (DIAGNOSTICS_PREFAULT_VALID_AXIS_1 |
                DIAGNOSTICS_PREFAULT_VALID_AXIS_2 |
                DIAGNOSTICS_PREFAULT_VALID_AXIS_3 |
                DIAGNOSTICS_PREFAULT_VALID_AXIS_4 |
                DIAGNOSTICS_PREFAULT_VALID_AUX)) == 0U);
    }

    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);
    CHECK(host_service_attach_aux_io(&service, &aux) == HOST_SERVICE_OK);
    CHECK(host_service_set_task_health(&service, UINT32_C(0x07)) ==
          HOST_SERVICE_OK);

    CHECK(host_service_process(&service, 99U) == HOST_SERVICE_OK);
    CHECK(diagnostics_prefault_count(&service.prefault_history) == 1U);
    CHECK(host_service_process(&service, 100U) == HOST_SERVICE_OK);
    CHECK(diagnostics_prefault_count(&service.prefault_history) == 2U);

    for (index = 2U; index <= DIAGNOSTICS_PREFAULT_CAPACITY; ++index) {
        CHECK(host_service_process(&service, index * 100U) == HOST_SERVICE_OK);
    }
    CHECK(host_service_read_prefault_snapshot(
              &service, samples, DIAGNOSTICS_PREFAULT_CAPACITY, &count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(count == DIAGNOSTICS_PREFAULT_CAPACITY);
    CHECK(samples[0].timestamp_ms == 100U);
    CHECK(samples[count - 1U].timestamp_ms ==
          DIAGNOSTICS_PREFAULT_CAPACITY * 100U);
    CHECK(samples[0].health.task_health == UINT32_C(0x07));
    CHECK((samples[count - 1U].valid_fields &
           (DIAGNOSTICS_PREFAULT_VALID_AXIS_1 |
            DIAGNOSTICS_PREFAULT_VALID_AXIS_2 |
            DIAGNOSTICS_PREFAULT_VALID_AXIS_3 |
            DIAGNOSTICS_PREFAULT_VALID_AXIS_4 |
            DIAGNOSTICS_PREFAULT_VALID_AUX |
            DIAGNOSTICS_PREFAULT_VALID_WATCHDOG |
            DIAGNOSTICS_PREFAULT_VALID_TASK_HEALTH)) ==
          (DIAGNOSTICS_PREFAULT_VALID_AXIS_1 |
           DIAGNOSTICS_PREFAULT_VALID_AXIS_2 |
           DIAGNOSTICS_PREFAULT_VALID_AXIS_3 |
           DIAGNOSTICS_PREFAULT_VALID_AXIS_4 |
           DIAGNOSTICS_PREFAULT_VALID_AUX |
           DIAGNOSTICS_PREFAULT_VALID_WATCHDOG |
           DIAGNOSTICS_PREFAULT_VALID_TASK_HEALTH));

    CHECK(host_service_freeze_prefault(&service) == DIAGNOSTICS_PREFAULT_OK);
    CHECK(host_service_freeze_prefault(&service) == DIAGNOSTICS_PREFAULT_OK);
    CHECK(host_service_read_prefault_snapshot(
              &service, frozen, DIAGNOSTICS_PREFAULT_CAPACITY, &frozen_count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(frozen_count == count);
    CHECK(memcmp(frozen, samples, sizeof(samples)) == 0);
    CHECK(host_service_process(&service, 6500U) == HOST_SERVICE_OK);
    CHECK(host_service_read_prefault_snapshot(
              &service, samples, DIAGNOSTICS_PREFAULT_CAPACITY, &count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(count == frozen_count);
    CHECK(memcmp(samples, frozen, sizeof(frozen)) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    return 0;
}

static size_t pending_fault_event_count(const struct host_service *service)
{
    size_t count = 0U;
    size_t index;

    for (index = 0U; index < HOST_SERVICE_FAULT_EVENT_CAPACITY; ++index) {
        if (service->fault_event_slots[index].pending) {
            ++count;
        }
    }
    return count;
}

static int test_prefault_status_poll_is_500ms_and_silent(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup_with_feedback(&axis1, "prefault-poll-axis-1",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    CHECK(fake_motor_setup_with_feedback(&axis2, "prefault-poll-axis-2",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    CHECK(fake_motor_setup_with_feedback(&axis3, "prefault-poll-axis-3",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;

    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);
    service.watchdog.timeout_ms = UINT32_MAX;
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);

    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(axis1.status_calls == 1U);
    CHECK(axis2.status_calls == 1U);
    CHECK(axis3.status_calls == 1U);
    CHECK(expect_no_tx(&service) == 0);

    /* 预故障总线读取放宽到 500 ms：400 ms 内不重复读总线。 */
    CHECK(host_service_process(&service, 400U) == HOST_SERVICE_OK);
    CHECK(axis1.status_calls == 1U);
    CHECK(axis2.status_calls == 1U);
    CHECK(axis3.status_calls == 1U);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(axis1.status_calls == 2U);
    CHECK(axis2.status_calls == 2U);
    CHECK(axis3.status_calls == 2U);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_motor_fault_freezes_prefault_and_records_only_fault(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup_with_feedback(&axis1, "fault-axis-1",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    CHECK(fake_motor_setup_with_feedback(&axis2, "fault-axis-2",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    CHECK(fake_motor_setup_with_feedback(&axis3, "fault-axis-3",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    axis1.status_override = true;
    axis1.status.valid_fields = MOTOR_STATUS_VALID_ALARM;
    axis1.status.alarm_code = UINT32_C(0x1234);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;

    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);
    service.watchdog.timeout_ms = UINT32_MAX;
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);

    /* The 100 ms diagnostic poll detects the alarm without emitting 0x82. */
    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(axis1.stop_calls == 1U);
    CHECK(host_service_process(&service, 1U) == HOST_SERVICE_OK);
    CHECK(service.fault_events_ready);
    CHECK(service.prefault_history.frozen);
    CHECK(pending_fault_event_count(&service) == 1U);
    CHECK(service.fault_event_slots[0].event.type == DIAGNOSTICS_EVENT_FAULT);
    CHECK(service.fault_event_slots[0].event.axis == 1U);
    CHECK(service.fault_event_slots[0].event.code == UINT32_C(0x1234));
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis2.stop_calls == 1U);
    CHECK(axis3.stop_calls == 1U);
    CHECK(service.fault_stop_results[0] == MOTOR_OK);
    CHECK(service.fault_stop_results[1] == MOTOR_OK);
    CHECK(service.fault_stop_results[2] == MOTOR_OK);
    CHECK(service.fault_stop_results[3] == MOTOR_OK);

    /* A fault incident keeps motion locked while its evidence is pending. */
    CHECK(feed_move_relative(&service, 0x1235U, 1U, 100, 2U) ==
          HOST_SERVICE_OK);
    CHECK(expect_response(&service, 0x1235U,
                          HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_FAULT) == 0);
    CHECK(axis1.move_relative_calls == 0U);

    /* The same latched alarm remains one incident, not a stream of events. */
    CHECK(host_service_process(&service, 100U) == HOST_SERVICE_OK);
    CHECK(pending_fault_event_count(&service) == 1U);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_motor_fault_records_stop_failure_per_failed_axis(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup_with_feedback(&axis1, "stop-fault-axis-1",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    CHECK(fake_motor_setup_with_feedback(&axis2, "stop-fault-axis-2",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    CHECK(fake_motor_setup_with_feedback(&axis3, "stop-fault-axis-3",
                                         &fake_status_feedback_ops) == MOTOR_OK);
    axis1.status_override = true;
    axis1.status.valid_fields = MOTOR_STATUS_VALID_ALARM;
    axis1.status.alarm_code = UINT32_C(0x55);
    axis2.stop_result = MOTOR_ERR_IO;
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;

    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);
    service.watchdog.timeout_ms = UINT32_MAX;
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);

    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 1U) == HOST_SERVICE_OK);
    CHECK((service.fault_stop_retry_mask & (UINT8_C(1) << 1U)) != 0U);
    CHECK(!service.fault_events_ready);
    CHECK(pending_fault_event_count(&service) == 0U);

    /* The retry is deliberately bounded and is sent only to axis 2. */
    CHECK(host_service_process(&service, 100U) == HOST_SERVICE_OK);
    CHECK(axis2.stop_calls == 1U);
    CHECK(host_service_process(&service, 101U) == HOST_SERVICE_OK);
    CHECK(axis2.stop_calls == 2U);
    CHECK(host_service_process(&service, 102U) == HOST_SERVICE_OK);
    CHECK(service.fault_events_ready);
    CHECK(pending_fault_event_count(&service) == 2U);
    CHECK(service.fault_event_slots[0].event.type == DIAGNOSTICS_EVENT_FAULT);
    CHECK(service.fault_event_slots[0].event.axis == 1U);
    CHECK(service.fault_event_slots[1].event.type ==
          DIAGNOSTICS_EVENT_STOP_FAILURE);
    CHECK(service.fault_event_slots[1].event.axis == 2U);
    CHECK(service.fault_event_slots[1].event.code == MOTOR_ERR_IO);
    CHECK(service.fault_stop_results[0] == MOTOR_OK);
    CHECK(service.fault_stop_results[1] == MOTOR_ERR_IO);
    CHECK(service.fault_stop_results[2] == MOTOR_OK);
    CHECK(service.fault_stop_results[3] == MOTOR_OK);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_diagnostic_retry_poll_and_abort(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct host_protocol_frame first;
    struct host_protocol_frame retry;
    uint16_t first_sequence;
    unsigned retry_index;

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup(&axis1, "diagnostic-retry-axis-1") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis2, "diagnostic-retry-axis-2") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis3, "diagnostic-retry-axis-3") == MOTOR_OK);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;

    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_record_reset(&diagnostics, 1U, 2U, 0) ==
          DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);
    service.watchdog.timeout_ms = UINT32_MAX;
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);

    /* The first valid heartbeat arms and queues the unsolicited announcement. */
    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &first) == HOST_PROTOCOL_OK);
    CHECK(first.type == HOST_PROTOCOL_TYPE_DIAGNOSTIC);
    CHECK(first.command == HOST_PROTOCOL_DIAGNOSTIC_COMMAND);
    CHECK(host_diagnostic_service_stream_active(&service.diagnostic_service));
    first_sequence = first.sequence;

    /* No ACK: each timeout produces exactly one queued retransmission. */
    for (retry_index = 0U; retry_index < HOST_DIAGNOSTIC_STREAM_MAX_RETRIES;
         ++retry_index) {
        CHECK(host_service_process(
                  &service,
                  (retry_index + 1U) * HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS) ==
              HOST_SERVICE_OK);
        CHECK(pop_frame(&service, &retry) == HOST_PROTOCOL_OK);
        CHECK(retry.type == HOST_PROTOCOL_TYPE_DIAGNOSTIC);
        CHECK(retry.command == HOST_PROTOCOL_DIAGNOSTIC_COMMAND);
        CHECK(retry.sequence != first_sequence);
        CHECK(retry.payload_length == first.payload_length);
        CHECK(memcmp(retry.payload, first.payload, first.payload_length) == 0);
        first_sequence = retry.sequence;
    }

    /* The next timeout exceeds the retry budget and aborts without a frame. */
    CHECK(host_service_process(
              &service,
              (HOST_DIAGNOSTIC_STREAM_MAX_RETRIES + 1U) *
                  HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS) ==
          HOST_PROTOCOL_RESULT_TIMEOUT);
    CHECK(host_diagnostic_service_stream_state(&service.diagnostic_service) ==
          HOST_DIAGNOSTIC_STREAM_ABORTED);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_watchdog_stops_aux_motion_preserves_light_and_records_diagnostic(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_aux_gpio_probe q0_0 = {0};
    struct host_aux_gpio_probe q0_1 = {0};
    struct host_aux_gpio_probe camera_light = {0};
    struct aux_io_config aux_config = {
        .q0_0 = {&q0_0, host_aux_gpio_probe_write},
        .q0_1 = {&q0_1, host_aux_gpio_probe_write},
        .camera_light = {&camera_light, host_aux_gpio_probe_write},
    };
    struct aux_io aux = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker diagnostics_worker = {0};
    struct aux_io_status aux_status;
    struct diagnostics_event event;

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup(&axis1, "aux-watchdog-axis-1") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis2, "aux-watchdog-axis-2") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis3, "aux-watchdog-axis-3") == MOTOR_OK);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;

    CHECK(aux_io_init(&aux, &aux_config) == AUX_IO_OK);
    CHECK(aux_io_set_camera_light(&aux, true) == AUX_IO_OK);
    CHECK(aux_io_set_motion_request(&aux, true, false, 0U) == AUX_IO_OK);
    CHECK(aux_io_get_status(&aux, 0U, &aux_status) == AUX_IO_OK);
    CHECK(aux_status.state == AUX_IO_STATE_FORWARD);
    CHECK(aux_status.q0_0_level && !aux_status.q0_1_level);
    CHECK(aux_status.camera_light_on);

    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    service.status_period_ms = UINT32_MAX;
    CHECK(host_service_attach_aux_io(&service, &aux) == HOST_SERVICE_OK);
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);
    diagnostics_worker_init(&diagnostics_worker, &diagnostics);
    CHECK(host_service_attach_storage_worker(&service, &diagnostics_worker,
                                              false) == HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(!host_watchdog_is_latched(&service.watchdog));

    /* Host disconnect must stop only auxiliary motion, preserve Q0.2, and
     * create one persistent diagnostic event alongside motor STOP_ALL. */
    CHECK(host_service_process(&service, HOST_SERVICE_WATCHDOG_TIMEOUT_MS) ==
          HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis2.stop_calls == 1U);
    CHECK(axis3.stop_calls == 1U);
    CHECK(aux_io_get_status(&aux, HOST_SERVICE_WATCHDOG_TIMEOUT_MS,
                            &aux_status) == AUX_IO_OK);
    CHECK(aux_status.state == AUX_IO_STATE_STOPPED);
    CHECK(!aux_status.q0_0_level && !aux_status.q0_1_level);
    CHECK(aux_status.camera_light_on);
    CHECK(!q0_0.level && !q0_1.level && camera_light.level);
    /* The synchronous STOP_ALL completion is drained in this pass; the
     * following service pass observes the completed safety action and only
     * then submits the durable watchdog event. */
    {
        int safety_process_ret = host_service_process(
            &service, HOST_SERVICE_WATCHDOG_TIMEOUT_MS + 1U);
        CHECK(safety_process_ret == HOST_SERVICE_OK ||
              safety_process_ret == HOST_SERVICE_STATUS_DROPPED);
    }
    /* Safety completion and durable persistence are separate milestones. */
    CHECK(diagnostics_event_count(&diagnostics) == 0U);
    CHECK(diagnostics_worker_step_at(&diagnostics_worker,
                                     HOST_SERVICE_WATCHDOG_TIMEOUT_MS) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    {
        int persistence_process_ret = host_service_process(
            &service, HOST_SERVICE_WATCHDOG_TIMEOUT_MS + 1U);
        CHECK(persistence_process_ret == HOST_SERVICE_OK ||
              persistence_process_ret == HOST_SERVICE_STATUS_DROPPED);
    }
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_HOST_DISCONNECT);
    CHECK(event.timestamp_ms == HOST_SERVICE_WATCHDOG_TIMEOUT_MS);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_watchdog_diagnostic_survives_clear_and_retries(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    struct diagnostics_event event;
    const uint32_t first_timeout = HOST_SERVICE_WATCHDOG_TIMEOUT_MS;
    const uint32_t first_capture = first_timeout + 1U;
    const uint32_t first_heartbeat = first_capture + 1U;
    const uint32_t second_heartbeat = first_heartbeat + 5U;
    const uint32_t second_timeout = second_heartbeat +
                                   HOST_SERVICE_WATCHDOG_TIMEOUT_MS;

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup(&axis1, "watchdog-pending-axis-1") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis2, "watchdog-pending-axis-2") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis3, "watchdog-pending-axis-3") == MOTOR_OK);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;
    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    service.next_status_ms = second_timeout + 1000U;
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);
    CHECK(feed_request(&service, 0x5101U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       0U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_process(&service, first_timeout) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    {
        int process_ret = host_service_process(&service, first_capture);
        CHECK(process_ret == HOST_SERVICE_OK ||
              process_ret == HOST_SERVICE_STATUS_DROPPED);
    }
    CHECK(service.watchdog_diagnostic_pending);
    CHECK(!service.watchdog_diagnostic_submitted);
    CHECK(service.watchdog_diagnostic_event.timestamp_ms == first_timeout);
    CHECK(diagnostics_event_count(&diagnostics) == 0U);

    /* Clearing the motion latch must not discard the frozen diagnostic. */
    CHECK(feed_request(&service, 0x5102U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       first_heartbeat) == HOST_SERVICE_OK);
    CHECK(feed_request(&service, 0x5103U,
                       HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                       first_heartbeat + 1U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 0x5103U,
                          HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(!host_watchdog_is_latched(&service.watchdog));
    CHECK(service.watchdog_diagnostic_pending);
    CHECK(service.watchdog_diagnostic_event.timestamp_ms == first_timeout);

    diagnostics_worker_init(&worker, &diagnostics);
    CHECK(host_service_attach_storage_worker(&service, &worker, false) ==
          HOST_SERVICE_OK);
    CHECK(host_service_process(&service, first_heartbeat + 2U) ==
          HOST_SERVICE_OK);
    CHECK(service.watchdog_diagnostic_submitted);
    CHECK(diagnostics_worker_step_at(&worker, first_heartbeat + 3U) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(host_service_process(&service, first_heartbeat + 4U) ==
          HOST_SERVICE_OK);
    CHECK(!service.watchdog_diagnostic_pending);
    CHECK(service.watchdog_diagnostic_recorded);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_HOST_DISCONNECT);
    CHECK(event.timestamp_ms == first_timeout);

    /* A later clear and disconnect cycle must produce a fresh event. */
    CHECK(feed_request(&service, 0x5104U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       second_heartbeat) == HOST_SERVICE_OK);
    CHECK(feed_request(&service, 0x5105U,
                       HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                       second_heartbeat + 1U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 0x5105U,
                          HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(!service.watchdog_diagnostic_recorded);
    CHECK(host_service_process(&service, second_timeout) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(host_service_process(&service, second_timeout + 1U) ==
          HOST_SERVICE_OK);
    CHECK(service.watchdog_diagnostic_pending);
    CHECK(service.watchdog_diagnostic_submitted);
    CHECK(diagnostics_worker_step_at(&worker, second_timeout + 2U) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_event_count(&diagnostics) == 2U);
    CHECK(host_service_process(&service, second_timeout + 3U) ==
          HOST_SERVICE_OK);
    CHECK(!service.watchdog_diagnostic_pending);
    CHECK(service.watchdog_diagnostic_recorded);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.timestamp_ms == second_timeout);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_watchdog_diagnostic_queue_full_retry_preserves_first_snapshot(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    struct diagnostics_event frozen_event;
    struct diagnostics_event event;
    struct diagnostics_worker_completion completion;
    const uint32_t first_timeout = HOST_SERVICE_WATCHDOG_TIMEOUT_MS;
    const uint32_t first_capture = first_timeout + 1U;
    uint32_t retry_deadline;
    const uint32_t checkpoint_token = UINT32_C(0xD100);
    const uint32_t generation = 1U;

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup(&axis1, "watchdog-queue-full-axis-1") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis2, "watchdog-queue-full-axis-2") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis3, "watchdog-queue-full-axis-3") == MOTOR_OK);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;
    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    diagnostics_worker_init(&worker, &diagnostics);
    for (unsigned i = 0U; i < DIAGNOSTICS_WORKER_QUEUE_CAPACITY; ++i) {
        CHECK(diagnostics_worker_submit_checkpoint(&worker,
                                                   checkpoint_token + i,
                                                   generation) == DIAGNOSTICS_OK);
    }
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    service.status_period_ms = UINT32_MAX;
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);
    CHECK(host_service_attach_storage_worker(&service, &worker, false) ==
          HOST_SERVICE_OK);
    CHECK(feed_request(&service, 0x5201U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       0U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    CHECK(host_service_process(&service, first_timeout) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    {
        int process_ret = host_service_process(&service, first_capture);
        CHECK(process_ret == HOST_SERVICE_OK ||
              process_ret == HOST_SERVICE_STATUS_DROPPED ||
              process_ret == DIAGNOSTICS_ERR_QUEUE_FULL);
    }
    CHECK(service.watchdog_diagnostic_pending);
    CHECK(!service.watchdog_diagnostic_submitted);
    CHECK(service.watchdog_diagnostic_last_error ==
          DIAGNOSTICS_ERR_QUEUE_FULL);
    frozen_event = service.watchdog_diagnostic_event;
    retry_deadline = service.watchdog_diagnostic_retry_after_ms;
    CHECK(retry_deadline > first_capture);
    CHECK(diagnostics_event_count(&diagnostics) == 0U);

    /* Free one request slot before the host retry deadline, and drain its
     * completion so the worker can later finish the watchdog event too. */
    CHECK(diagnostics_worker_step_at(&worker, first_capture + 1U) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_worker_poll_token(&worker, checkpoint_token, generation,
                                        &completion) == DIAGNOSTICS_OK);
    CHECK(completion.kind == DIAGNOSTICS_WORKER_CHECKPOINT);
    CHECK(completion.status == DIAGNOSTICS_OK);
    /* This pass is only the backoff-boundary probe.  The host may report an
     * unrelated status error while preserving the pending watchdog event; the
     * state assertions below are the contract under test. */
    (void)host_service_process(&service, retry_deadline - 1U);
    CHECK(service.watchdog_diagnostic_pending);
    CHECK(!service.watchdog_diagnostic_submitted);
    CHECK(service.watchdog_diagnostic_last_error ==
          DIAGNOSTICS_ERR_QUEUE_FULL);
    CHECK(service.watchdog_diagnostic_event.timestamp_ms ==
          frozen_event.timestamp_ms);
    CHECK(service.watchdog_diagnostic_event.type == frozen_event.type);
    CHECK(service.watchdog_diagnostic_event.axis == frozen_event.axis);
    CHECK(service.watchdog_diagnostic_event.code == frozen_event.code);
    CHECK(service.watchdog_diagnostic_event.detail == frozen_event.detail);

    (void)host_service_process(&service, retry_deadline);
    CHECK(service.watchdog_diagnostic_pending);
    CHECK(service.watchdog_diagnostic_submitted);
    CHECK(service.watchdog_diagnostic_last_error == DIAGNOSTICS_OK);

    /* Seven queued checkpoints remain, followed by the retried event. */
    for (unsigned i = 0U; i < DIAGNOSTICS_WORKER_QUEUE_CAPACITY; ++i) {
        CHECK(diagnostics_worker_step_at(&worker, retry_deadline + 1U + i) ==
              DIAGNOSTICS_OK);
    }
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    (void)host_service_process(&service, retry_deadline + 20U);
    CHECK(!service.watchdog_diagnostic_pending);
    CHECK(service.watchdog_diagnostic_recorded);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == frozen_event.type);
    CHECK(event.timestamp_ms == frozen_event.timestamp_ms);
    /* The public event API uses axis 0 for a non-axis event; the wire/storage
     * representation normalizes DIAGNOSTICS_AXIS_NONE (0xFF) to that value. */
    CHECK(event.axis == (frozen_event.axis == DIAGNOSTICS_AXIS_NONE
                             ? 0U : frozen_event.axis));
    CHECK(event.code == frozen_event.code);
    CHECK(event.detail == frozen_event.detail);

    /* A later service pass must not submit or persist the same fault again. */
    (void)host_service_process(&service, retry_deadline + 21U);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.timestamp_ms == frozen_event.timestamp_ms);
    CHECK(event.type == frozen_event.type);
    CHECK(event.axis == (frozen_event.axis == DIAGNOSTICS_AXIS_NONE
                             ? 0U : frozen_event.axis));
    CHECK(event.code == frozen_event.code);
    CHECK(event.detail == frozen_event.detail);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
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
    CHECK(drain_status_frames(&service, 4U) == 0);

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
    CHECK(drain_status_frames(&service, 4U) == 0);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_late_queued_heartbeat_cannot_bypass_fifo_expiry(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint8_t payload[8];

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "fifo-heartbeat-axis-1") == MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);

    /* Establish a lease, then queue stale motion before a timely heartbeat. */
    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(host_protocol_payload_write_i64(payload, sizeof(payload), 0U, 100) ==
          HOST_PROTOCOL_OK);
    CHECK(queue_request_payload_at(&service, 2U,
                                   HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                                   payload, sizeof(payload), 0U) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_request_payload_at(&service, 3U, HOST_PROTOCOL_CMD_HEARTBEAT,
                                   0U, NULL, 0U, 499U) == HOST_TRANSPORT_OK);

    /* The queue tail heartbeat must not hide the stale FIFO head. */
    CHECK(host_service_process(&service, 501U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(service.watchdog_stop_attempted);
    CHECK(axis1.stop_calls == 1U);
    CHECK(axis1.move_relative_calls == 0U);
    CHECK(expect_response(&service, 2U, HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U,
                          HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED) == 0);
    CHECK(drain_status_frames(&service, 4U) == 0);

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
    CHECK(drain_status_frames(&service, 3U) == 0);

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
    unsigned safety_submit_calls;
    bool fail_first_safety_submit;
    uint8_t fail_safety_stop_axis_mask;
    unsigned safety_stop_submit_attempts[HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT];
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
    struct deferred_port_fixture *fixture =
        (struct deferred_port_fixture *)context;
    uint8_t axis_index;

    if (fixture == NULL || job == NULL || !job->valid) {
        return HOST_MOTOR_PORT_ERR_INVALID_JOB;
    }

    ++fixture->safety_submit_calls;
    if (job->operation == HOST_MOTOR_JOB_STOP &&
        job->axis >= 1U && job->axis <= HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT) {
        axis_index = (uint8_t)(job->axis - 1U);
        ++fixture->safety_stop_submit_attempts[axis_index];
    }

    if (fixture->fail_first_safety_submit &&
        fixture->safety_submit_calls == 1U) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }
    if (job->operation == HOST_MOTOR_JOB_STOP &&
        job->axis >= 1U && job->axis <= HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT &&
        (fixture->fail_safety_stop_axis_mask &
         (uint8_t)(1U << (job->axis - 1U))) != 0U) {
        return HOST_MOTOR_PORT_ERR_BUSY;
    }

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
    if (completion->operation == HOST_MOTOR_JOB_STOP_ALL) {
        for (unsigned axis = 0U; axis < HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT; ++axis) {
            completion->stop_results[axis] = MOTOR_OK;
        }
    }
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
    CHECK(expect_rx_request_at(&service, 0U, 13U, HOST_PROTOCOL_CMD_ENABLE) == 0);
    CHECK(expect_rx_request_at(&service, 1U, 14U, HOST_PROTOCOL_CMD_ENABLE) == 0);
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
    CHECK(expect_rx_request_at(&service, 0U, 12U,
                               HOST_PROTOCOL_CMD_ENABLE) == 0);
    CHECK(expect_rx_request_at(&service, 1U, 13U,
                               HOST_PROTOCOL_CMD_HEARTBEAT) == 0);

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
    CHECK(expect_rx_request_at(&service, 0U, 13U,
                               HOST_PROTOCOL_CMD_ENABLE) == 0);

    CHECK(host_service_process(&service, 4U) == HOST_SERVICE_OK);
    CHECK(service.transport.rx_count == 1U);
    CHECK(service.watchdog.last_heartbeat_ms == 3U);
    CHECK(expect_rx_request_at(&service, 0U, 13U,
                               HOST_PROTOCOL_CMD_ENABLE) == 0);

    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

static int test_response_backpressure_counts_safety_response_job(void)
{
    struct fake_motor axis1;
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};

    fake_freertos_reset();
    CHECK(fake_motor_setup(&axis1, "response-backpressure-safety-axis-1") ==
          MOTOR_OK);
    axes[0] = &axis1.base;
    CHECK(prepare_full_response_capacity(&service, &port_fixture, axes) == 0);

    /* Move the outstanding response job into the safety slot so the test
     * exercises both public reservation flags without requiring a second
     * asynchronous fake-port queue. */
    service.pending_user_safety = service.pending_command;
    service.pending_user_safety_valid = true;
    service.pending_command_valid = false;

    CHECK(queue_request_payload_at(&service, 12U, HOST_PROTOCOL_CMD_ENABLE,
                                   1U, NULL, 0U, 3U) == HOST_SERVICE_OK);
    CHECK(queue_request_payload_at(&service, 13U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 3U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 3U) == HOST_SERVICE_OK);

    CHECK(service.transport.rx_count == 2U);
    CHECK(service.pending_user_safety_valid);
    CHECK(service.watchdog.last_heartbeat_ms == 0U);
    CHECK(expect_rx_request_at(&service, 0U, 12U,
                               HOST_PROTOCOL_CMD_ENABLE) == 0);
    CHECK(expect_rx_request_at(&service, 1U, 13U,
                               HOST_PROTOCOL_CMD_HEARTBEAT) == 0);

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
    CHECK(service.watchdog_stop_results[3] == MOTOR_OK);
    CHECK(service.watchdog_stop_retry_mask == retry_axis2_mask);
    CHECK(service.watchdog_stop_retry_after_ms ==
          500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS);
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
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
    CHECK(service.watchdog_stop_attempts[3] == 1U);

    /* A retry remains a single in-flight per-axis job even if the service is
     * polled repeatedly at the retry deadline. */
    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(service.pending_watchdog_valid);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 2U);
    CHECK(service.watchdog_stop_attempts[1] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);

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
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 0U);
        CHECK(service.watchdog_stop_results[axis] ==
              MOTOR_ERR_NOT_INITIALIZED);
    }
    return 0;
}

static int test_watchdog_stop_submit_failure_is_bounded(void)
{
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    const uint8_t all_axes_mask =
        (uint8_t)((1U << HOST_DISPATCH_LOGICAL_AXIS_COUNT) - 1U);
    const uint8_t axis2_mask = (uint8_t)(1U << 1U);
    const uint8_t axis3_mask = (uint8_t)(1U << 2U);
    const uint8_t axis4_mask = (uint8_t)(1U << 3U);
    uint32_t retry_deadline =
        500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS;

    fake_freertos_reset();
    deferred_port_init(&port_fixture, axes);
    port_fixture.fail_first_safety_submit = true;
    port_fixture.fail_safety_stop_axis_mask = axis2_mask;
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);

    CHECK(queue_request_payload_at(&service, 1U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 0U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 0U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);

    /* The initial STOP_ALL safety submission fails before any Job is queued.
     * It still consumes exactly one attempt for every affected axis and
     * schedules one bounded retry window. */
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(service.watchdog_stop_attempted);
    CHECK(!service.pending_watchdog_valid);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(port_fixture.safety_submit_calls == 1U);
    CHECK(service.watchdog_stop_retry_mask == all_axes_mask);
    CHECK(service.watchdog_stop_retry_after_ms == retry_deadline);
    CHECK(service.watchdog_stop_attempts[0] == 1U);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] == 1U);
    CHECK(service.watchdog_stop_attempts[3] == 1U);

    /* Polling before the deadline cannot turn the failed submission into a
     * busy loop or a second attempt. */
    CHECK(host_service_process(&service, retry_deadline - 1U) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 1U);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(service.watchdog_stop_attempts[0] == 1U);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] == 1U);
    CHECK(service.watchdog_stop_attempts[3] == 1U);

    /* Axis 1 is the first failed axis and its retry is accepted. */
    CHECK(host_service_process(&service, retry_deadline) == HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 2U);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 1U);
    CHECK(port_fixture.safety_stop_submit_attempts[0] == 1U);
    CHECK(service.watchdog_stop_attempts[0] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] == 1U);
    CHECK(service.watchdog_stop_attempts[3] == 1U);
    CHECK(service.watchdog_stop_retry_mask ==
          (uint8_t)(axis2_mask | axis3_mask | axis4_mask));

    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 1U;
    port_fixture.completion.motor_result = MOTOR_OK;
    CHECK(host_service_process(&service, retry_deadline) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[0] == MOTOR_OK);

    /* Axis 2 is the only configured failed retry.  The failed submission is
     * counted as its second and final attempt, and its bit is not re-added. */
    CHECK(host_service_process(&service, retry_deadline +
                               HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 3U);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(port_fixture.safety_stop_submit_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[1] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_results[1] != MOTOR_OK);
    CHECK((service.watchdog_stop_retry_mask & axis2_mask) == 0U);
    CHECK((service.watchdog_stop_retry_mask & axis3_mask) != 0U);
    CHECK((service.watchdog_stop_retry_mask & axis4_mask) != 0U);
    CHECK(service.watchdog_stop_retry_after_ms ==
          retry_deadline + 2U * HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS);

    /* Axis 3 remains eligible and receives exactly one retry. */
    CHECK(host_service_process(
              &service,
              retry_deadline + 2U * HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 4U);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 3U);
    CHECK(port_fixture.safety_stop_submit_attempts[2] == 1U);
    CHECK(service.watchdog_stop_attempts[2] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[3] == 1U);
    CHECK(service.watchdog_stop_retry_mask == axis4_mask);

    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 3U;
    port_fixture.completion.motor_result = MOTOR_OK;
    CHECK(host_service_process(
              &service,
              retry_deadline + 2U * HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[2] == MOTOR_OK);

    /* The unconfigured logical DC axis remains failed and is retried once
     * after the physical axes have drained. */
    CHECK(host_service_process(
              &service,
              retry_deadline + 3U * HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 5U);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 4U);
    CHECK(port_fixture.safety_stop_submit_attempts[3] == 1U);
    CHECK(service.watchdog_stop_attempts[3] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_retry_mask == 0U);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 4U;
    port_fixture.completion.motor_result = MOTOR_ERR_NOT_CONFIGURED;
    port_fixture.completion.protocol_result = HOST_PROTOCOL_RESULT_NOT_CONFIGURED;
    CHECK(host_service_process(
              &service,
              retry_deadline + 3U * HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[3] == MOTOR_ERR_NOT_CONFIGURED);

    /* A further poll cannot create a third attempt for axis 2, axis 4, or any
     * other axis, and a successful axis is not retried. */
    CHECK(host_service_process(
              &service,
              retry_deadline + 3U * HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 5U);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(port_fixture.safety_stop_submit_attempts[0] == 1U);
    CHECK(port_fixture.safety_stop_submit_attempts[1] == 1U);
    CHECK(port_fixture.safety_stop_submit_attempts[2] == 1U);
    CHECK(port_fixture.safety_stop_submit_attempts[3] == 1U);
    CHECK(service.watchdog_stop_attempts[0] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[1] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[2] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[3] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    return 0;
}

static int test_watchdog_partial_stop_retries_only_failed_axes(void)
{
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint8_t failed_axes = (uint8_t)((1U << 0U) | (1U << 2U));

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
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP_ALL);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.stop_results[0] = MOTOR_ERR_IO;
    port_fixture.completion.stop_results[1] = MOTOR_OK;
    port_fixture.completion.stop_results[2] = MOTOR_ERR_TIMEOUT;
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);

    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_retry_mask == failed_axes);
    CHECK(service.watchdog_stop_retry_after_ms ==
          500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS);
    CHECK(service.watchdog_stop_attempts[0] == 1U);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] == 1U);
    CHECK(service.watchdog_stop_results[0] == MOTOR_ERR_IO);
    CHECK(service.watchdog_stop_results[1] == MOTOR_OK);
    CHECK(service.watchdog_stop_results[2] == MOTOR_ERR_TIMEOUT);

    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS - 1U) ==
          HOST_SERVICE_OK);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(service.watchdog_stop_attempts[0] == 1U);
    CHECK(service.watchdog_stop_attempts[2] == 1U);

    /* The first retry is the lowest failed axis, and only that axis is
     * consumed from the retry mask. */
    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 1U);
    CHECK(service.watchdog_stop_retry_mask == (uint8_t)(1U << 2U));
    CHECK(service.watchdog_stop_attempts[0] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] == 1U);

    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.axis == 1U);
    CHECK(service.watchdog_stop_attempts[0] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);

    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 1U;
    port_fixture.completion.motor_result = MOTOR_OK;
    CHECK(host_service_process(
              &service,
              500U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS) ==
          HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_retry_mask == (uint8_t)(1U << 2U));
    CHECK(service.watchdog_stop_results[0] == MOTOR_OK);
    CHECK(service.watchdog_stop_retry_after_ms ==
          600U + HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS);

    CHECK(host_service_process(&service, 699U) == HOST_SERVICE_OK);
    CHECK(!port_fixture.pending_job_valid);

    /* The second retry is the other failed axis; a successful axis is never
     * retried, and no axis can receive a third attempt. */
    CHECK(host_service_process(&service, 700U) == HOST_SERVICE_OK);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.axis == 3U);
    CHECK(service.watchdog_stop_retry_mask == 0U);
    CHECK(service.watchdog_stop_attempts[0] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);

    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 3U;
    port_fixture.completion.motor_result = MOTOR_ERR_TIMEOUT;
    CHECK(host_service_process(&service, 700U) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[2] == MOTOR_ERR_TIMEOUT);
    CHECK(host_service_process(&service, 800U) == HOST_SERVICE_OK);
    CHECK(!port_fixture.pending_job_valid);
    CHECK(service.watchdog_stop_attempts[0] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    CHECK(service.watchdog_stop_attempts[1] == 1U);
    CHECK(service.watchdog_stop_attempts[2] ==
          HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS);
    return 0;
}

static int test_clear_watchdog_invalidates_stale_stop_completion(void)
{
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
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
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.stop_results[0] = MOTOR_OK;
    port_fixture.completion.stop_results[1] = MOTOR_ERR_IO;
    port_fixture.completion.stop_results[2] = MOTOR_OK;
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(service.watchdog_stop_retry_mask == (uint8_t)(1U << 1U));

    CHECK(host_service_process(&service, 600U) == HOST_SERVICE_OK);
    CHECK(service.pending_watchdog_valid);
    CHECK(port_fixture.pending_job_valid);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 2U);

    /* CLEAR succeeds while the old retry is still in flight. */
    CHECK(queue_request_payload_at(&service, 2U,
                                   HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                                   NULL, 0U, 601U) == HOST_SERVICE_OK);
    CHECK(queue_request_payload_at(&service, 3U,
                                   HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                                   NULL, 0U, 602U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 602U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 3U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(host_watchdog_is_ready(&service.watchdog));
    CHECK(service.pending_watchdog_valid);
    CHECK(service.pending_watchdog_generation != service.watchdog_generation);
    CHECK(!service.watchdog_stop_attempted);
    CHECK(service.watchdog_stop_retry_mask == 0U);
    CHECK(service.watchdog_stop_retry_after_ms == 0U);
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 0U);
        CHECK(service.watchdog_stop_results[axis] ==
              MOTOR_ERR_NOT_INITIALIZED);
    }

    /* The completion belongs to the pre-CLEAR generation and must only
     * release the in-flight slot, never restore retry state. */
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 2U;
    port_fixture.completion.motor_result = MOTOR_ERR_IO;
    port_fixture.completion.stop_results[0] = MOTOR_ERR_TIMEOUT;
    port_fixture.completion.stop_results[1] = MOTOR_ERR_TIMEOUT;
    port_fixture.completion.stop_results[2] = MOTOR_ERR_TIMEOUT;
    port_fixture.completion.stop_results[3] = MOTOR_ERR_TIMEOUT;
    CHECK(host_service_process(&service, 603U) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_retry_mask == 0U);
    CHECK(service.watchdog_stop_retry_after_ms == 0U);
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 0U);
        CHECK(service.watchdog_stop_results[axis] ==
              MOTOR_ERR_NOT_INITIALIZED);
    }
    CHECK(host_service_process(&service, 800U) == HOST_SERVICE_OK);
    CHECK(!port_fixture.pending_job_valid);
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
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS);
    CHECK(frame.axis == 4U);
    CHECK(frame.payload_length == 28U);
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
static int test_axis4_unconfigured_status_period_and_stop_all(void)
{
    struct fake_motor motors[HOST_DISPATCH_AXIS_COUNT];
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct host_protocol_frame frame;
    uint16_t value;
    uint32_t reserved;
    unsigned axis;
    unsigned cycle;

    fake_freertos_reset();
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(fake_motor_setup_with_feedback(&motors[axis], "periodic-physical-axis",
                                              &fake_status_feedback_ops) == MOTOR_OK);
        axes[axis] = &motors[axis].base;
    }
    CHECK(host_service_test_fixture_init_dc(&fixture, &service, axes, 0U, false) == HOST_SERVICE_OK);
    CHECK(service.dispatch.dc == NULL && fixture.worker.dc == NULL);
    CHECK(service.status_period_ms == 500U);
    CHECK(feed_request(&service, 0x4700U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) == HOST_SERVICE_OK);
    for (cycle = 1U; cycle <= 2U; ++cycle) {
        const uint32_t deadline = 500U * cycle;
        CHECK(feed_request(&service, (uint16_t)(0x4700U + cycle),
                           HOST_PROTOCOL_CMD_HEARTBEAT, 0U, deadline - 1U) == HOST_SERVICE_OK);
        CHECK(expect_no_tx(&service) == 0);
        CHECK(host_service_process(&service, deadline) == HOST_SERVICE_OK);
        for (axis = 1U; axis <= 4U; ++axis) {
            CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
            CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS && frame.axis == axis);
            CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS);
            CHECK(frame.payload_length == (axis == 4U ? 28U : 40U));
            CHECK(read_result(&frame, &value) == HOST_PROTOCOL_OK);
            CHECK(value == (axis == 4U ? HOST_PROTOCOL_RESULT_NOT_CONFIGURED : HOST_PROTOCOL_RESULT_OK));
            if (axis == 4U) {
                CHECK(host_protocol_payload_read_u16(frame.payload, 28U, 2U, &value) == HOST_PROTOCOL_OK);
                CHECK(value == 0U);
                CHECK(host_protocol_payload_read_u16(frame.payload, 28U, 4U, &value) == HOST_PROTOCOL_OK);
                CHECK(value == 0U);
                CHECK(host_protocol_payload_read_u32(frame.payload, 28U, 12U, &reserved) == HOST_PROTOCOL_OK);
                CHECK(reserved == 0U);
            }
        }
        CHECK(expect_no_tx(&service) == 0);
    }
    CHECK(feed_request(&service, 0x470FU, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 999U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(feed_request(&service, 0x4710U, HOST_PROTOCOL_CMD_STOP_ALL, 0U, 1000U) == HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.sequence == 0x4710U && frame.payload_length == 10U);
    CHECK(read_result(&frame, &value) == HOST_PROTOCOL_OK);
    CHECK(value == HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK);
    CHECK(host_protocol_payload_read_u16(frame.payload, 10U, 8U, &value) == HOST_PROTOCOL_OK);
    CHECK(value == HOST_PROTOCOL_RESULT_NOT_CONFIGURED);
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(host_protocol_payload_read_u16(frame.payload, 10U,
                                              (uint16_t)(2U + 2U * axis), &value) == HOST_PROTOCOL_OK);
        CHECK(value == HOST_PROTOCOL_RESULT_OK);
    }
    CHECK(expect_no_tx(&service) == 0);
    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(fake_motor_cleanup(&motors[axis]) == MOTOR_OK);
    }
    return 0;
}

static int test_watchdog_axis4_retry_completion_identity_and_clear_reset(void)
{
    struct host_service service = {0};
    struct deferred_port_fixture port_fixture;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    const uint8_t axis4_mask = (uint8_t)(1U << 3U);
    unsigned axis;

    deferred_port_init(&port_fixture, axes);
    CHECK(host_service_init(&service, axes, &port_fixture.port, 0U) == HOST_SERVICE_OK);
    disable_periodic_status(&service);
    CHECK(feed_request(&service, 0x4800U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) == HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP_ALL);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.stop_results[3] = MOTOR_ERR_IO;
    CHECK(host_service_process(&service, 500U) == HOST_SERVICE_OK);
    CHECK(service.watchdog_stop_retry_mask == axis4_mask);
    CHECK(service.watchdog_stop_results[3] == MOTOR_ERR_IO);
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 1U);
    }
    CHECK(host_service_process(&service, 599U) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid && port_fixture.safety_submit_calls == 1U);
    CHECK(host_service_process(&service, 600U) == HOST_SERVICE_OK);
    CHECK(service.pending_watchdog_valid && port_fixture.safety_submit_calls == 2U);
    CHECK(port_fixture.last_job.operation == HOST_MOTOR_JOB_STOP);
    CHECK(port_fixture.last_job.axis == 4U);
    CHECK(service.watchdog_stop_attempts[3] == 2U);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    /* A completion from a physical axis cannot release the DC retry slot. */
    port_fixture.completion.axis = 3U;
    CHECK(host_service_process(&service, 600U) == HOST_SERVICE_ERR_COMPLETION);
    CHECK(service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[3] == MOTOR_ERR_IO);
    CHECK(deferred_port_inject_synthetic(&port_fixture) == HOST_MOTOR_PORT_OK);
    port_fixture.completion.axis = 4U;
    port_fixture.completion.motor_result = MOTOR_ERR_TIMEOUT;
    port_fixture.completion.protocol_result = HOST_PROTOCOL_RESULT_OK;
    port_fixture.completion.stop_results[3] = MOTOR_OK;
    CHECK(host_service_process(&service, 600U) == HOST_SERVICE_OK);
    CHECK(!service.pending_watchdog_valid);
    CHECK(service.watchdog_stop_results[3] == MOTOR_ERR_TIMEOUT);
    CHECK(service.watchdog_stop_retry_mask == 0U);
    CHECK(host_service_process(&service, 900U) == HOST_SERVICE_OK);
    CHECK(port_fixture.safety_submit_calls == 2U);
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 1U);
        CHECK(service.watchdog_stop_results[axis] == MOTOR_OK);
    }
    CHECK(feed_request(&service, 0x4801U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 901U) == HOST_SERVICE_OK);
    CHECK(feed_request(&service, 0x4802U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U, 902U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 0x4802U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG,
                          0U, HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(!host_watchdog_is_latched(&service.watchdog));
    CHECK(!service.watchdog_stop_attempted && service.watchdog_stop_retry_mask == 0U);
    for (axis = 0U; axis < HOST_DISPATCH_LOGICAL_AXIS_COUNT; ++axis) {
        CHECK(service.watchdog_stop_attempts[axis] == 0U);
        CHECK(service.watchdog_stop_results[axis] == MOTOR_ERR_NOT_INITIALIZED);
    }
    CHECK(expect_no_tx(&service) == 0);
    return 0;
}

static int test_aux_forward_durable_staging(void)
{
    struct fake_motor axis1;
    struct fake_motor axis2;
    struct fake_motor axis3;
    struct host_service service = {0};
    struct host_service_test_fixture fixture = {0};
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct host_aux_gpio_probe q0_0 = {0};
    struct host_aux_gpio_probe q0_1 = {0};
    struct host_aux_gpio_probe camera_light = {0};
    struct aux_io_config aux_config = {
        .q0_0 = {&q0_0, host_aux_gpio_probe_write},
        .q0_1 = {&q0_1, host_aux_gpio_probe_write},
        .camera_light = {&camera_light, host_aux_gpio_probe_write},
    };
    struct aux_io aux = {0};
    struct host_diagnostic_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};

    fake_freertos_reset();
    memset(&flash, UINT8_C(0xFF), sizeof(flash));
    CHECK(fake_motor_setup(&axis1, "aux-durable-axis-1") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis2, "aux-durable-axis-2") == MOTOR_OK);
    CHECK(fake_motor_setup(&axis3, "aux-durable-axis-3") == MOTOR_OK);
    axes[0] = &axis1.base;
    axes[1] = &axis2.base;
    axes[2] = &axis3.base;

    CHECK(aux_io_init(&aux, &aux_config) == AUX_IO_OK);
    storage.ops = &host_diagnostic_flash_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(host_service_test_fixture_init(&fixture, &service, axes, 0U) ==
          HOST_SERVICE_OK);
    disable_periodic_status(&service);
    CHECK(host_service_attach_aux_io(&service, &aux) == HOST_SERVICE_OK);
    CHECK(host_service_attach_diagnostics(&service, &diagnostics) ==
          HOST_SERVICE_OK);
    diagnostics_worker_init(&worker, &diagnostics);
    CHECK(host_service_attach_storage_worker(&service, &worker, false) ==
          HOST_SERVICE_OK);

    CHECK(feed_request(&service, 1U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U, 0U) ==
          HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 1U) == HOST_SERVICE_OK);

    /* AUX_FORWARD is durable-first: the command is staged, and no response
     * may be emitted until the journal write completes. */
    CHECK(feed_request(&service, 2U, HOST_PROTOCOL_CMD_AUX_FORWARD, 0U, 10U) ==
          HOST_SERVICE_OK);
    CHECK(host_service_process(&service, 10U) == HOST_SERVICE_OK);
    CHECK(expect_no_tx(&service) == 0);
    CHECK(!q0_0.level);

    /* One worker step performs the journal write. */
    CHECK(diagnostics_worker_step_at(&worker, 11U) == DIAGNOSTICS_OK);

    /* The next pass observes the completion, executes the aux command and
     * finally returns OK. */
    CHECK(host_service_process(&service, 12U) == HOST_SERVICE_OK);
    CHECK(expect_response(&service, 2U, HOST_PROTOCOL_CMD_AUX_FORWARD, 0U,
                          HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(q0_0.level);
    CHECK(!q0_1.level);

    CHECK(host_service_test_fixture_deinit(&fixture) == 0);
    CHECK(fake_motor_cleanup(&axis3) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis2) == MOTOR_OK);
    CHECK(fake_motor_cleanup(&axis1) == MOTOR_OK);
    return 0;
}

int main(void)
{
    CHECK(test_axis4_unconfigured_status_period_and_stop_all() == 0);
    CHECK(test_watchdog_axis4_retry_completion_identity_and_clear_reset() == 0);
    CHECK(test_existing_service_protocol_flow() == 0);
    CHECK(test_service_rejects_invalid_and_uninitialized_axes() == 0);
    CHECK(test_watchdog_safety_stop_is_per_axis_and_retriggerable() == 0);
    CHECK(test_watchdog_stop_does_not_enable_or_resume_motion() == 0);
    CHECK(test_prefault_sampling_ring_and_freeze() == 0);
    CHECK(test_prefault_status_poll_is_500ms_and_silent() == 0);
    CHECK(test_motor_fault_freezes_prefault_and_records_only_fault() == 0);
    CHECK(test_motor_fault_records_stop_failure_per_failed_axis() == 0);
    CHECK(test_watchdog_stops_aux_motion_preserves_light_and_records_diagnostic() == 0);
    CHECK(test_watchdog_diagnostic_survives_clear_and_retries() == 0);
    CHECK(test_watchdog_diagnostic_queue_full_retry_preserves_first_snapshot() == 0);
    CHECK(test_diagnostic_retry_poll_and_abort() == 0);
    CHECK(test_rx_event_budget_preserves_excess_events() == 0);
    CHECK(test_response_backpressure_preserves_fifo_head() == 0);
    CHECK(test_response_backpressure_consumes_only_fifo_heartbeat() == 0);
    CHECK(test_response_backpressure_counts_safety_response_job() == 0);
    CHECK(test_watchdog_partial_stop_retries_once_per_failed_axis() == 0);
    CHECK(test_watchdog_stop_submit_failure_is_bounded() == 0);
    CHECK(test_watchdog_partial_stop_retries_only_failed_axes() == 0);
    CHECK(test_clear_watchdog_invalidates_stale_stop_completion() == 0);
    CHECK(test_timely_queued_heartbeat_does_not_false_latch() == 0);
    CHECK(test_late_queued_heartbeat_cannot_bypass_fifo_expiry() == 0);
    CHECK(test_expired_lease_stops_before_queued_motion() == 0);
    CHECK(test_status_port_error_preserves_watchdog_snapshot() == 0);
    CHECK(test_deferred_command_waits_for_completion() == 0);
    CHECK(test_deferred_completion_is_drained_before_next_request() == 0);
    CHECK(test_deferred_completion_identity_mismatch_is_not_accepted() == 0);
    CHECK(test_deferred_status_completion_is_status_frame() == 0);
    CHECK(test_aux_forward_durable_staging() == 0);
    puts("host_service tests passed");
    return 0;
}

