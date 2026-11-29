#include "host_transport.h"

#include <stdio.h>
#include <string.h>

#define CHECK(condition)                                                        \
    do {                                                                       \
        if (!(condition)) {                                                    \
            fprintf(stderr, "CHECK failed at %s:%d: %s\n",                  \
                    __FILE__, __LINE__, #condition);                           \
            return 1;                                                          \
        }                                                                      \
    } while (0)

static int make_request(struct host_protocol_frame *frame,
                        uint16_t sequence,
                        uint8_t command,
                        uint8_t axis,
                        const uint8_t *payload,
                        uint16_t payload_length)
{
    host_protocol_frame_init(frame,
                              HOST_PROTOCOL_TYPE_REQUEST,
                              sequence,
                              command,
                              axis);
    if (payload_length > HOST_PROTOCOL_MAX_PAYLOAD) {
        return 1;
    }
    frame->payload_length = payload_length;
    if (payload_length != 0U) {
        memcpy(frame->payload, payload, payload_length);
    }
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK ? 0 : 1;
}

static int make_response(struct host_protocol_frame *frame,
                         uint16_t sequence,
                         uint8_t command,
                         uint8_t axis,
                         uint16_t result)
{
    uint8_t payload[2];

    payload[0] = (uint8_t)(result & 0xFFU);
    payload[1] = (uint8_t)((result >> 8U) & 0xFFU);
    host_protocol_frame_init(frame,
                             HOST_PROTOCOL_TYPE_RESPONSE,
                             sequence,
                             command,
                             axis);
    frame->payload_length = sizeof(payload);
    memcpy(frame->payload, payload, sizeof(payload));
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK ? 0 : 1;
}

static int make_status(struct host_protocol_frame *frame,
                       uint16_t sequence,
                       uint8_t axis,
                       uint8_t marker)
{
    host_protocol_frame_init(frame,
                             HOST_PROTOCOL_TYPE_STATUS,
                             sequence,
                             HOST_PROTOCOL_CMD_GET_STATUS,
                             axis);
    frame->payload_length = 40U;
    memset(frame->payload, 0, frame->payload_length);
    frame->payload[0] = marker;
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK ? 0 : 1;
}

static int make_diagnostic(struct host_protocol_frame *frame,
                           uint16_t sequence,
                           uint8_t marker)
{
    host_protocol_frame_init(frame,
                             HOST_PROTOCOL_TYPE_DIAGNOSTIC,
                             sequence,
                             HOST_PROTOCOL_DIAGNOSTIC_COMMAND,
                             0U);
    frame->payload_length = HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH;
    memset(frame->payload, 0, frame->payload_length);
    frame->payload[0] = HOST_PROTOCOL_DIAGNOSTIC_VERSION;
    frame->payload[1] = (uint8_t)(HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST |
                                  HOST_PROTOCOL_DIAGNOSTIC_FLAG_LAST);
    frame->payload[2] = marker;
    frame->payload[6] = 1U;
    frame->payload[8] = HOST_PROTOCOL_DIAGNOSTIC_RECORD_KIND_EVENT;
    frame->payload[9] = 0U;
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK ? 0 : 1;
}

static int frames_equal(const struct host_protocol_frame *left,
                        const struct host_protocol_frame *right)
{
    if (left == NULL || right == NULL) {
        return 0;
    }
    if (left->version != right->version ||
        left->type != right->type ||
        left->sequence != right->sequence ||
        left->command != right->command ||
        left->axis != right->axis ||
        left->payload_length != right->payload_length) {
        return 0;
    }
    return left->payload_length == 0U ||
           memcmp(left->payload, right->payload, left->payload_length) == 0;
}

static int encode_frame(const struct host_protocol_frame *frame,
                        uint8_t *buffer,
                        size_t capacity,
                        size_t *length)
{
    return host_protocol_encode(frame, buffer, capacity, length);
}

static int test_split_rx(void)
{
    struct host_transport transport;
    struct host_protocol_frame expected;
    struct host_protocol_frame actual;
    uint8_t wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t wire_length = 0U;
    size_t split;

    CHECK(make_request(&expected,
                       10U,
                       HOST_PROTOCOL_CMD_GET_STATUS,
                       1U,
                       NULL,
                       0U) == 0);
    CHECK(encode_frame(&expected, wire, sizeof(wire), &wire_length) ==
          HOST_PROTOCOL_OK);
    split = wire_length / 2U;

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_feed_rx(&transport, wire, split) == HOST_TRANSPORT_OK);
    CHECK(host_transport_pop_rx_frame(&transport, &actual) ==
          HOST_TRANSPORT_ERR_RX_EMPTY);
    CHECK(host_transport_feed_rx(&transport,
                                 &wire[split],
                                 wire_length - split) == HOST_TRANSPORT_OK);
    CHECK(host_transport_pop_rx_frame(&transport, &actual) == HOST_TRANSPORT_OK);
    CHECK(frames_equal(&actual, &expected));
    CHECK(host_transport_pop_rx_frame(&transport, &actual) ==
          HOST_TRANSPORT_ERR_RX_EMPTY);
    return 0;
}

static int test_rx_event_timestamps_and_peek(void)
{
    struct host_transport transport;
    struct host_protocol_frame expected;
    struct host_transport_rx_event event;
    uint8_t wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t wire_length = 0U;
    size_t split;

    CHECK(make_request(&expected,
                       11U,
                       HOST_PROTOCOL_CMD_GET_STATUS,
                       1U,
                       NULL,
                       0U) == 0);
    CHECK(encode_frame(&expected, wire, sizeof(wire), &wire_length) ==
          HOST_PROTOCOL_OK);
    split = wire_length / 2U;

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_feed_rx_at(&transport, wire, split, 100U) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_peek_rx_event(&transport, 0U, &event) ==
          HOST_TRANSPORT_ERR_RX_EMPTY);
    CHECK(host_transport_feed_rx_at(&transport, &wire[split],
                                    wire_length - split, 101U) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_peek_rx_event(&transport, 0U, &event) ==
          HOST_TRANSPORT_OK);
    CHECK(event.frame.sequence == expected.sequence);
    CHECK(event.timestamp_valid != 0U);
    CHECK(event.received_at_ms == 101U);
    /* Peek preserves FIFO contents for the service's watchdog preflight. */
    CHECK(host_transport_peek_rx_event(&transport, 0U, &event) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_pop_rx_event(&transport, &event) == HOST_TRANSPORT_OK);
    CHECK(event.timestamp_valid != 0U);
    CHECK(event.received_at_ms == 101U);
    CHECK(host_transport_pop_rx_event(&transport, &event) ==
          HOST_TRANSPORT_ERR_RX_EMPTY);

    /* Legacy feeds remain valid but explicitly carry no receive timestamp. */
    expected.sequence = 12U;
    CHECK(encode_frame(&expected, wire, sizeof(wire), &wire_length) ==
          HOST_PROTOCOL_OK);
    CHECK(host_transport_feed_rx(&transport, wire, wire_length) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_pop_rx_event(&transport, &event) == HOST_TRANSPORT_OK);
    CHECK(event.frame.sequence == expected.sequence);
    CHECK(event.timestamp_valid == 0U);
    return 0;
}

static int test_concatenated_rx(void)
{
    struct host_transport transport;
    struct host_protocol_frame first;
    struct host_protocol_frame second;
    struct host_protocol_frame actual;
    uint8_t first_wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t second_wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t joined[HOST_PROTOCOL_MAX_FRAME_SIZE * 2U];
    size_t first_length = 0U;
    size_t second_length = 0U;
    size_t joined_length;

    CHECK(make_request(&first,
                       11U,
                       HOST_PROTOCOL_CMD_HEARTBEAT,
                       0U,
                       NULL,
                       0U) == 0);
    CHECK(make_request(&second,
                       12U,
                       HOST_PROTOCOL_CMD_GET_MODE,
                       2U,
                       NULL,
                       0U) == 0);
    CHECK(encode_frame(&first, first_wire, sizeof(first_wire), &first_length) ==
          HOST_PROTOCOL_OK);
    CHECK(encode_frame(&second, second_wire, sizeof(second_wire), &second_length) ==
          HOST_PROTOCOL_OK);
    memcpy(joined, first_wire, first_length);
    memcpy(&joined[first_length], second_wire, second_length);
    joined_length = first_length + second_length;

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_feed_rx(&transport, joined, joined_length) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_pop_rx_frame(&transport, &actual) == HOST_TRANSPORT_OK);
    CHECK(frames_equal(&actual, &first));
    CHECK(host_transport_pop_rx_frame(&transport, &actual) == HOST_TRANSPORT_OK);
    CHECK(frames_equal(&actual, &second));
    CHECK(host_transport_pop_rx_frame(&transport, &actual) ==
          HOST_TRANSPORT_ERR_RX_EMPTY);
    return 0;
}

static int test_bad_crc_does_not_create_event(void)
{
    struct host_transport transport;
    struct host_protocol_frame expected;
    struct host_protocol_frame actual;
    struct host_transport_queue_status status;
    uint8_t bad_wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t good_wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t bad_length = 0U;
    size_t good_length = 0U;

    CHECK(make_request(&expected,
                       13U,
                       HOST_PROTOCOL_CMD_GET_DEVICE_INFO,
                       0U,
                       NULL,
                       0U) == 0);
    CHECK(encode_frame(&expected,
                       bad_wire,
                       sizeof(bad_wire),
                       &bad_length) == HOST_PROTOCOL_OK);
    bad_wire[bad_length - 1U] ^= 0x01U;

    CHECK(make_request(&expected,
                       14U,
                       HOST_PROTOCOL_CMD_GET_DEVICE_INFO,
                       0U,
                       NULL,
                       0U) == 0);
    CHECK(encode_frame(&expected,
                       good_wire,
                       sizeof(good_wire),
                       &good_length) == HOST_PROTOCOL_OK);

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_feed_rx(&transport, bad_wire, bad_length) ==
          HOST_TRANSPORT_ERR_PROTOCOL);
    CHECK(host_transport_pop_rx_frame(&transport, &actual) ==
          HOST_TRANSPORT_ERR_RX_EMPTY);
    CHECK(host_transport_get_queue_status(&transport, &status) ==
          HOST_TRANSPORT_OK);
    CHECK(status.last_rx_protocol_error == HOST_PROTOCOL_ERR_CRC);

    /* 坏帧被重新同步后，后续合法帧仍然可以交付。 */
    CHECK(host_transport_feed_rx(&transport, good_wire, good_length) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_pop_rx_frame(&transport, &actual) == HOST_TRANSPORT_OK);
    CHECK(actual.sequence == 14U);
    return 0;
}

static int test_rx_queue_full_is_bounded(void)
{
    struct host_transport transport;
    struct host_protocol_frame frame;
    struct host_transport_queue_status status;
    uint8_t wire[HOST_PROTOCOL_MAX_FRAME_SIZE *
                 (HOST_TRANSPORT_RX_FRAME_CAPACITY + 1U)];
    size_t frame_length = 0U;
    size_t stream_length = 0U;
    size_t index;

    CHECK(make_request(&frame,
                       20U,
                       HOST_PROTOCOL_CMD_GET_DEVICE_INFO,
                       0U,
                       NULL,
                       0U) == 0);
    CHECK(encode_frame(&frame, wire, sizeof(wire), &frame_length) ==
          HOST_PROTOCOL_OK);
    for (index = 0U; index < HOST_TRANSPORT_RX_FRAME_CAPACITY + 1U; ++index) {
        frame.sequence = (uint16_t)(20U + index);
        CHECK(encode_frame(&frame,
                           &wire[stream_length],
                           sizeof(wire) - stream_length,
                           &frame_length) == HOST_PROTOCOL_OK);
        stream_length += frame_length;
    }

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_feed_rx(&transport, wire, stream_length) ==
          HOST_TRANSPORT_ERR_RX_FULL);
    CHECK(host_transport_get_queue_status(&transport, &status) ==
          HOST_TRANSPORT_OK);
    CHECK(status.rx_count == HOST_TRANSPORT_RX_FRAME_CAPACITY);
    CHECK(status.rx_dropped_frames == 1U);
    return 0;
}

static int pop_and_compare_wire(struct host_transport *transport,
                                const struct host_protocol_frame *expected)
{
    uint8_t expected_wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t actual_wire[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t expected_length = 0U;
    size_t actual_length = 0U;

    CHECK(encode_frame(expected,
                       expected_wire,
                       sizeof(expected_wire),
                       &expected_length) == HOST_PROTOCOL_OK);
    CHECK(host_transport_pop_tx_bytes(transport,
                                     actual_wire,
                                     sizeof(actual_wire),
                                     &actual_length) == HOST_TRANSPORT_OK);
    CHECK(actual_length == expected_length);
    CHECK(memcmp(actual_wire, expected_wire, expected_length) == 0);
    return 0;
}

static int test_tx_priority_and_no_interleaving(void)
{
    struct host_transport transport;
    struct host_protocol_frame response;
    struct host_protocol_frame safety;
    struct host_protocol_frame status;
    uint8_t small[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;

    CHECK(make_response(&response,
                        30U,
                        HOST_PROTOCOL_CMD_ENABLE,
                        1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_response(&safety,
                        31U,
                        HOST_PROTOCOL_CMD_STOP,
                        1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_status(&status, 32U, 1U, 0xA2U) == 0);

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_enqueue_tx_frame(&transport,
                                          &status,
                                          HOST_TRANSPORT_TX_PRIORITY_STATUS) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_enqueue_tx_frame(&transport,
                                          &response,
                                          HOST_TRANSPORT_TX_PRIORITY_RESPONSE) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_enqueue_tx_frame(&transport,
                                          &safety,
                                          HOST_TRANSPORT_TX_PRIORITY_SAFETY) ==
          HOST_TRANSPORT_OK);

    /* 一个 pop 只会返回一个完整高优先级帧，状态不能插入其中。 */
    CHECK(host_transport_pop_tx_bytes(&transport,
                                     small,
                                     1U,
                                     &length) ==
          HOST_TRANSPORT_ERR_BUFFER_TOO_SMALL);
    CHECK(length == 0U);
    CHECK(pop_and_compare_wire(&transport, &response) == 0);
    CHECK(pop_and_compare_wire(&transport, &safety) == 0);
    CHECK(pop_and_compare_wire(&transport, &status) == 0);
    CHECK(host_transport_pop_tx_bytes(&transport,
                                     small,
                                     sizeof(small),
                                     &length) == HOST_TRANSPORT_ERR_TX_EMPTY);
    return 0;
}

static int test_diagnostic_slot_isolated_from_status_and_high_priority(void)
{
    struct host_transport transport;
    struct host_protocol_frame response;
    struct host_protocol_frame safety;
    struct host_protocol_frame diagnostic;
    struct host_protocol_frame status;
    struct host_transport_queue_status queue_status;
    size_t dropped = 0U;
    size_t index;

    CHECK(make_response(&response, 60U, HOST_PROTOCOL_CMD_ENABLE, 1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_response(&safety, 61U, HOST_PROTOCOL_CMD_STOP, 1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_diagnostic(&diagnostic, 62U, 0xD2U) == 0);
    CHECK(make_status(&status, 70U, 1U, 0x70U) == 0);
    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);

    CHECK(host_transport_enqueue_tx_frame(
              &transport, &diagnostic,
              HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC) == HOST_TRANSPORT_OK);
    diagnostic.sequence = 63U;
    CHECK(host_transport_enqueue_tx_frame(
              &transport, &diagnostic,
              HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC) ==
          HOST_TRANSPORT_ERR_TX_QUEUE_FULL);

    for (index = 0U; index < HOST_TRANSPORT_TX_STATUS_CAPACITY; ++index) {
        status.sequence = (uint16_t)(70U + index);
        status.payload[0] = (uint8_t)index;
        CHECK(host_transport_enqueue_tx_frame(
                  &transport, &status,
                  HOST_TRANSPORT_TX_PRIORITY_STATUS) == HOST_TRANSPORT_OK);
    }
    status.sequence = 75U;
    CHECK(host_transport_enqueue_tx_frame(
              &transport, &status, HOST_TRANSPORT_TX_PRIORITY_STATUS) ==
          HOST_TRANSPORT_STATUS_DROPPED);

    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_diagnostic_count == 1U);
    CHECK(queue_status.tx_diagnostic_capacity ==
          HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY);
    CHECK(queue_status.tx_status_count == HOST_TRANSPORT_TX_STATUS_CAPACITY);

    /* High-priority response/safety frames remain ahead of the diagnostic
     * slot; STATUS pressure cannot evict the diagnostic fragment. */
    CHECK(host_transport_enqueue_tx_frame(
              &transport, &response, HOST_TRANSPORT_TX_PRIORITY_RESPONSE) ==
          HOST_TRANSPORT_OK);
    CHECK(host_transport_enqueue_tx_frame(
              &transport, &safety, HOST_TRANSPORT_TX_PRIORITY_SAFETY) ==
          HOST_TRANSPORT_OK);
    CHECK(pop_and_compare_wire(&transport, &response) == 0);
    CHECK(pop_and_compare_wire(&transport, &safety) == 0);
    diagnostic.sequence = 62U;
    CHECK(pop_and_compare_wire(&transport, &diagnostic) == 0);

    CHECK(host_transport_drop_status_queue(&transport, &dropped) ==
          HOST_TRANSPORT_OK);
    CHECK(dropped == HOST_TRANSPORT_TX_STATUS_CAPACITY);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_diagnostic_count == 0U);
    CHECK(queue_status.tx_status_count == 0U);
    return 0;
}

static int test_tx_peek_commit_preserves_priority_and_counts(void)
{
    struct host_transport transport;
    struct host_protocol_frame response;
    struct host_protocol_frame safety;
    struct host_protocol_frame diagnostic;
    struct host_protocol_frame status;
    struct host_transport_queue_status queue_status;
    enum host_transport_tx_priority priority;
    uint8_t peeked[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t expected[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t peeked_length = 0U;
    size_t expected_length = 0U;

    CHECK(make_response(&response,
                        70U,
                        HOST_PROTOCOL_CMD_ENABLE,
                        1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_response(&safety,
                        73U,
                        HOST_PROTOCOL_CMD_STOP,
                        1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_diagnostic(&diagnostic, 71U, 0xA5U) == 0);
    CHECK(make_status(&status, 72U, 1U, 0x5AU) == 0);
    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);

    CHECK(host_transport_enqueue_tx_frame(
              &transport,
              &diagnostic,
              HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC) == HOST_TRANSPORT_OK);
    CHECK(host_transport_enqueue_tx_frame(
              &transport,
              &status,
              HOST_TRANSPORT_TX_PRIORITY_STATUS) == HOST_TRANSPORT_OK);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_diagnostic_count == 1U);
    CHECK(queue_status.tx_status_count == 1U);

    CHECK(encode_frame(&diagnostic, expected, sizeof(expected),
                       &expected_length) == HOST_PROTOCOL_OK);
    CHECK(host_transport_peek_tx_bytes(&transport,
                                       peeked,
                                       sizeof(peeked),
                                       &peeked_length,
                                       &priority) == HOST_TRANSPORT_OK);
    CHECK(priority == HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC);
    CHECK(peeked_length == expected_length);
    CHECK(memcmp(peeked, expected, expected_length) == 0);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_diagnostic_count == 1U);
    CHECK(queue_status.tx_status_count == 1U);

    CHECK(host_transport_enqueue_tx_frame(
              &transport,
              &response,
              HOST_TRANSPORT_TX_PRIORITY_RESPONSE) == HOST_TRANSPORT_OK);
    CHECK(host_transport_enqueue_tx_frame(
              &transport,
              &safety,
              HOST_TRANSPORT_TX_PRIORITY_SAFETY) == HOST_TRANSPORT_OK);
    CHECK(encode_frame(&response, expected, sizeof(expected),
                       &expected_length) == HOST_PROTOCOL_OK);
    CHECK(host_transport_peek_tx_bytes(&transport,
                                       peeked,
                                       sizeof(peeked),
                                       &peeked_length,
                                       &priority) == HOST_TRANSPORT_OK);
    CHECK(priority == HOST_TRANSPORT_TX_PRIORITY_RESPONSE);
    CHECK(peeked_length == expected_length);
    CHECK(memcmp(peeked, expected, expected_length) == 0);
    CHECK(host_transport_commit_tx_frame(&transport) == HOST_TRANSPORT_OK);

    /* SAFETY 与 RESPONSE 共用高优先级 FIFO，但 peek 必须保留真实类别。 */
    CHECK(encode_frame(&safety, expected, sizeof(expected),
                       &expected_length) == HOST_PROTOCOL_OK);
    CHECK(host_transport_peek_tx_bytes(&transport,
                                       peeked,
                                       sizeof(peeked),
                                       &peeked_length,
                                       &priority) == HOST_TRANSPORT_OK);
    CHECK(priority == HOST_TRANSPORT_TX_PRIORITY_SAFETY);
    CHECK(peeked_length == expected_length);
    CHECK(memcmp(peeked, expected, expected_length) == 0);
    CHECK(host_transport_commit_tx_frame(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_priority_count == 0U);
    CHECK(queue_status.tx_diagnostic_count == 1U);
    CHECK(queue_status.tx_status_count == 1U);

    CHECK(host_transport_peek_tx_bytes(&transport,
                                       peeked,
                                       sizeof(peeked),
                                       &peeked_length,
                                       &priority) == HOST_TRANSPORT_OK);
    CHECK(priority == HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC);
    CHECK(host_transport_commit_tx_frame(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_peek_tx_bytes(&transport,
                                       peeked,
                                       sizeof(peeked),
                                       &peeked_length,
                                       &priority) == HOST_TRANSPORT_OK);
    CHECK(priority == HOST_TRANSPORT_TX_PRIORITY_STATUS);
    CHECK(host_transport_commit_tx_frame(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_commit_tx_frame(&transport) ==
          HOST_TRANSPORT_ERR_TX_EMPTY);
    return 0;
}

static int test_tx_full_and_status_drop_policy(void)
{
    struct host_transport transport;
    struct host_protocol_frame response;
    struct host_protocol_frame status;
    struct host_transport_queue_status queue_status;
    uint8_t output[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t output_length = 0U;
    size_t dropped = 0U;
    size_t index;

    CHECK(make_response(&response,
                        40U,
                        HOST_PROTOCOL_CMD_ENABLE,
                        1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(make_status(&status, 50U, 1U, 0x00U) == 0);

    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    for (index = 0U; index < HOST_TRANSPORT_TX_PRIORITY_CAPACITY; ++index) {
        response.sequence = (uint16_t)(40U + index);
        CHECK(host_transport_enqueue_tx_frame(
                  &transport,
                  &response,
                  HOST_TRANSPORT_TX_PRIORITY_RESPONSE) == HOST_TRANSPORT_OK);
    }
    CHECK(host_transport_enqueue_tx_frame(&transport,
                                          &response,
                                          HOST_TRANSPORT_TX_PRIORITY_RESPONSE) ==
          HOST_TRANSPORT_ERR_TX_QUEUE_FULL);

    for (index = 0U; index < HOST_TRANSPORT_TX_STATUS_CAPACITY; ++index) {
        status.sequence = (uint16_t)(50U + index);
        status.payload[0] = (uint8_t)index;
        CHECK(host_transport_enqueue_tx_frame(&transport,
                                              &status,
                                              HOST_TRANSPORT_TX_PRIORITY_STATUS) ==
              HOST_TRANSPORT_OK);
    }
    status.sequence = 54U;
    status.payload[0] = 4U;
    CHECK(host_transport_enqueue_tx_frame(&transport,
                                          &status,
                                          HOST_TRANSPORT_TX_PRIORITY_STATUS) ==
          HOST_TRANSPORT_STATUS_DROPPED);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_priority_count == HOST_TRANSPORT_TX_PRIORITY_CAPACITY);
    CHECK(queue_status.tx_status_count == HOST_TRANSPORT_TX_STATUS_CAPACITY);
    CHECK(queue_status.tx_status_dropped_frames == 1U);

    /* 低优先级队列可以被上层一次性清空。 */
    CHECK(host_transport_drop_status_queue(&transport, &dropped) ==
          HOST_TRANSPORT_OK);
    CHECK(dropped == HOST_TRANSPORT_TX_STATUS_CAPACITY);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_status_count == 0U);

    /* 清空状态队列不会影响高优先级响应。 */
    CHECK(host_transport_pop_tx_bytes(&transport,
                                     output,
                                     sizeof(output),
                                     &output_length) == HOST_TRANSPORT_OK);
    CHECK(output_length != 0U);
    return 0;
}

int main(void)
{
    CHECK(test_split_rx() == 0);
    CHECK(test_rx_event_timestamps_and_peek() == 0);
    CHECK(test_concatenated_rx() == 0);
    CHECK(test_bad_crc_does_not_create_event() == 0);
    CHECK(test_rx_queue_full_is_bounded() == 0);
    CHECK(test_tx_priority_and_no_interleaving() == 0);
    CHECK(test_diagnostic_slot_isolated_from_status_and_high_priority() == 0);
    CHECK(test_tx_peek_commit_preserves_priority_and_counts() == 0);
    CHECK(test_tx_full_and_status_drop_policy() == 0);
    puts("host transport tests passed");
    return 0;
}
