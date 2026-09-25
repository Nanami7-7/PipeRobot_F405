#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_protocol.h"
#include "host_service.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static int feed_request(struct host_service *service,
                        uint16_t sequence,
                        uint8_t command,
                        uint8_t axis,
                        uint32_t now_ms)
{
    struct host_protocol_frame request;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    int ret;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, axis);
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

int main(void)
{
    struct host_service service = {0};
    struct host_protocol_frame frame;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    uint16_t result = UINT16_C(0xFFFF);
    unsigned status_count;
    int ret;

    ret = host_service_init(&service, axes, 0U);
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
    CHECK(host_service_process(&service, 1000U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    for (status_count = 0U; status_count < 3U; ++status_count) {
        CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
        CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    }
    CHECK(feed_request(&service, 3U, HOST_PROTOCOL_CMD_HEARTBEAT, 0U,
                       1001U) == HOST_SERVICE_OK);
    CHECK(host_watchdog_is_latched(&service.watchdog));
    CHECK(pop_frame(&service, &frame) == HOST_TRANSPORT_ERR_TX_EMPTY);

    CHECK(feed_request(&service, 4U, HOST_PROTOCOL_CMD_CLEAR_WATCHDOG, 0U,
                       1002U) == HOST_SERVICE_OK);
    CHECK(pop_frame(&service, &frame) == HOST_PROTOCOL_OK);
    CHECK(frame.command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG);
    CHECK(read_result(&frame, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(!host_watchdog_is_latched(&service.watchdog));

    printf("host_service tests passed\\n");
    return 0;
}
