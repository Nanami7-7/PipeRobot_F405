/**
 * @file    host_transport.c
 * @brief   固定容量、非阻塞的上位机协议传输队列实现。
 */
#include "host_transport.h"

#include <string.h>

static int transport_is_ready(const struct host_transport *transport)
{
    return transport != NULL && transport->initialized != 0U;
}

static size_t ring_next(size_t index, size_t capacity)
{
    ++index;
    return index == capacity ? 0U : index;
}

static int tx_priority_is_high(enum host_transport_tx_priority priority)
{
    return priority == HOST_TRANSPORT_TX_PRIORITY_RESPONSE ||
           priority == HOST_TRANSPORT_TX_PRIORITY_SAFETY;
}

static int tx_priority_is_diagnostic(enum host_transport_tx_priority priority)
{
    return priority == HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC;
}

struct rx_feed_context {
    struct host_transport *transport;
    uint32_t received_at_ms;
    uint8_t timestamp_valid;
};

static int rx_frame_callback(const struct host_protocol_frame *frame,
                             void *context)
{
    struct rx_feed_context *feed = (struct rx_feed_context *)context;
    struct host_transport *transport;
    struct host_transport_rx_event *event;

    if (frame == NULL || feed == NULL ||
        !transport_is_ready(feed->transport)) {
        return 0;
    }
    transport = feed->transport;

    if (transport->rx_count >= HOST_TRANSPORT_RX_FRAME_CAPACITY) {
        /* 保留队列中较早的事件，丢弃新到达的事件，避免覆盖未消费数据。 */
        ++transport->rx_dropped_frames;
        return 0;
    }

    event = &transport->rx_events[transport->rx_tail];
    event->frame = *frame;
    event->received_at_ms = feed->received_at_ms;
    event->timestamp_valid = feed->timestamp_valid;
    transport->rx_tail = ring_next(transport->rx_tail,
                                   HOST_TRANSPORT_RX_FRAME_CAPACITY);
    ++transport->rx_count;
    return 0;
}

static void tx_queue_push(struct host_transport_tx_slot *queue,
                          size_t capacity,
                          size_t *tail,
                          size_t *count,
                          const uint8_t *data,
                          size_t length,
                          enum host_transport_tx_priority priority)
{
    struct host_transport_tx_slot *slot = &queue[*tail];

    memcpy(slot->data, data, length);
    slot->length = (uint16_t)length;
    slot->priority = priority;
    *tail = ring_next(*tail, capacity);
    ++*count;
}

static void tx_queue_pop(struct host_transport_tx_slot *queue,
                         size_t capacity,
                         size_t *head,
                         size_t *count,
                         uint8_t *buffer,
                         size_t *length)
{
    struct host_transport_tx_slot *slot = &queue[*head];

    memcpy(buffer, slot->data, slot->length);
    *length = slot->length;
    *head = ring_next(*head, capacity);
    --*count;
}

int host_transport_init(struct host_transport *transport)
{
    if (transport == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }

    memset(transport, 0, sizeof(*transport));
    host_protocol_parser_init(&transport->rx_parser);
    transport->last_rx_protocol_error = HOST_PROTOCOL_OK;
    transport->initialized = 1U;
    return HOST_TRANSPORT_OK;
}

static int feed_rx(struct host_transport *transport,
                   const uint8_t *data,
                   size_t length,
                   uint32_t received_at_ms,
                   uint8_t timestamp_valid)
{
    size_t dropped_before;
    int parser_result;
    struct rx_feed_context feed;

    if (transport == NULL || (data == NULL && length != 0U)) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }

    feed.transport = transport;
    feed.received_at_ms = received_at_ms;
    feed.timestamp_valid = timestamp_valid;
    dropped_before = transport->rx_dropped_frames;
    parser_result = host_protocol_parser_feed(&transport->rx_parser,
                                              data,
                                              length,
                                              rx_frame_callback,
                                              &feed);
    if (parser_result != HOST_PROTOCOL_OK) {
        transport->last_rx_protocol_error = parser_result;
        return HOST_TRANSPORT_ERR_PROTOCOL;
    }

    if (transport->rx_dropped_frames != dropped_before) {
        return HOST_TRANSPORT_ERR_RX_FULL;
    }

    return HOST_TRANSPORT_OK;
}

int host_transport_feed_rx(struct host_transport *transport,
                           const uint8_t *data,
                           size_t length)
{
    return feed_rx(transport, data, length, 0U, 0U);
}

int host_transport_feed_rx_at(struct host_transport *transport,
                              const uint8_t *data,
                              size_t length,
                              uint32_t received_at_ms)
{
    return feed_rx(transport, data, length, received_at_ms, 1U);
}

int host_transport_peek_rx_event(
    const struct host_transport *transport,
    size_t offset,
    struct host_transport_rx_event *event)
{
    size_t index;

    if (transport == NULL || event == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }
    if (offset >= transport->rx_count) {
        return HOST_TRANSPORT_ERR_RX_EMPTY;
    }

    index = (transport->rx_head + offset) % HOST_TRANSPORT_RX_FRAME_CAPACITY;
    *event = transport->rx_events[index];
    return HOST_TRANSPORT_OK;
}

int host_transport_pop_rx_event(struct host_transport *transport,
                                struct host_transport_rx_event *event)
{
    if (transport == NULL || event == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }
    if (transport->rx_count == 0U) {
        return HOST_TRANSPORT_ERR_RX_EMPTY;
    }

    *event = transport->rx_events[transport->rx_head];
    transport->rx_head = ring_next(transport->rx_head,
                                   HOST_TRANSPORT_RX_FRAME_CAPACITY);
    --transport->rx_count;
    return HOST_TRANSPORT_OK;
}

int host_transport_pop_rx_frame(struct host_transport *transport,
                                struct host_protocol_frame *frame)
{
    struct host_transport_rx_event event;
    int ret;

    if (frame == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    ret = host_transport_pop_rx_event(transport, &event);
    if (ret == HOST_TRANSPORT_OK) {
        *frame = event.frame;
    }
    return ret;
}

int host_transport_enqueue_tx_frame(
    struct host_transport *transport,
    const struct host_protocol_frame *frame,
    enum host_transport_tx_priority priority)
{
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t encoded_length = 0U;
    int protocol_result;

    if (transport == NULL || frame == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }
    if (!tx_priority_is_high(priority) &&
        !tx_priority_is_diagnostic(priority) &&
        priority != HOST_TRANSPORT_TX_PRIORITY_STATUS) {
        return HOST_TRANSPORT_ERR_INVALID_PRIORITY;
    }

    protocol_result = host_protocol_encode(frame,
                                           encoded,
                                           sizeof(encoded),
                                           &encoded_length);
    if (protocol_result != HOST_PROTOCOL_OK) {
        return HOST_TRANSPORT_ERR_INVALID_FRAME;
    }

    if (tx_priority_is_high(priority)) {
        if (transport->tx_priority_count >=
            HOST_TRANSPORT_TX_PRIORITY_CAPACITY) {
            return HOST_TRANSPORT_ERR_TX_QUEUE_FULL;
        }
        tx_queue_push(transport->tx_priority,
                      HOST_TRANSPORT_TX_PRIORITY_CAPACITY,
                      &transport->tx_priority_tail,
                      &transport->tx_priority_count,
                      encoded,
                      encoded_length,
                      priority);
        return HOST_TRANSPORT_OK;
    }

    if (tx_priority_is_diagnostic(priority)) {
        if (transport->tx_diagnostic_count >=
            HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY) {
            /* 诊断流必须保留当前分片，不能像 STATUS 一样覆盖旧帧。 */
            return HOST_TRANSPORT_ERR_TX_QUEUE_FULL;
        }
        tx_queue_push(transport->tx_diagnostic,
                      HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY,
                      &transport->tx_diagnostic_tail,
                      &transport->tx_diagnostic_count,
                      encoded,
                      encoded_length,
                      priority);
        return HOST_TRANSPORT_OK;
    }

    if (transport->tx_status_count >= HOST_TRANSPORT_TX_STATUS_CAPACITY) {
        /* 周期性状态以最新值为准，先丢弃最旧状态，再接纳新状态。 */
        transport->tx_status_head = ring_next(
            transport->tx_status_head, HOST_TRANSPORT_TX_STATUS_CAPACITY);
        --transport->tx_status_count;
        ++transport->tx_status_dropped_frames;
        tx_queue_push(transport->tx_status,
                      HOST_TRANSPORT_TX_STATUS_CAPACITY,
                      &transport->tx_status_tail,
                      &transport->tx_status_count,
                      encoded,
                      encoded_length,
                      priority);
        return HOST_TRANSPORT_STATUS_DROPPED;
    }

    tx_queue_push(transport->tx_status,
                  HOST_TRANSPORT_TX_STATUS_CAPACITY,
                  &transport->tx_status_tail,
                  &transport->tx_status_count,
                  encoded,
                  encoded_length,
                  priority);
    return HOST_TRANSPORT_OK;
}

int host_transport_peek_tx_bytes(
    const struct host_transport *transport,
    uint8_t *buffer,
    size_t capacity,
    size_t *length,
    enum host_transport_tx_priority *priority)
{
    const struct host_transport_tx_slot *slot;

    if (transport == NULL || buffer == NULL || length == NULL ||
        priority == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    *length = 0U;
    *priority = HOST_TRANSPORT_TX_PRIORITY_STATUS;
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }

    if (transport->tx_priority_count != 0U) {
        slot = &transport->tx_priority[transport->tx_priority_head];
        *priority = slot->priority;
    } else if (transport->tx_diagnostic_count != 0U) {
        slot = &transport->tx_diagnostic[transport->tx_diagnostic_head];
        *priority = HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC;
    } else if (transport->tx_status_count != 0U) {
        slot = &transport->tx_status[transport->tx_status_head];
        *priority = HOST_TRANSPORT_TX_PRIORITY_STATUS;
    } else {
        return HOST_TRANSPORT_ERR_TX_EMPTY;
    }

    if (capacity < slot->length) {
        return HOST_TRANSPORT_ERR_BUFFER_TOO_SMALL;
    }
    memcpy(buffer, slot->data, slot->length);
    *length = slot->length;
    return HOST_TRANSPORT_OK;
}

int host_transport_commit_tx_frame(struct host_transport *transport)
{
    if (transport == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }

    if (transport->tx_priority_count != 0U) {
        transport->tx_priority_head = ring_next(
            transport->tx_priority_head, HOST_TRANSPORT_TX_PRIORITY_CAPACITY);
        --transport->tx_priority_count;
    } else if (transport->tx_diagnostic_count != 0U) {
        transport->tx_diagnostic_head = ring_next(
            transport->tx_diagnostic_head, HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY);
        --transport->tx_diagnostic_count;
    } else if (transport->tx_status_count != 0U) {
        transport->tx_status_head = ring_next(
            transport->tx_status_head, HOST_TRANSPORT_TX_STATUS_CAPACITY);
        --transport->tx_status_count;
    } else {
        return HOST_TRANSPORT_ERR_TX_EMPTY;
    }
    return HOST_TRANSPORT_OK;
}

int host_transport_pop_tx_bytes(struct host_transport *transport,
                                uint8_t *buffer,
                                size_t capacity,
                                size_t *length)
{
    struct host_transport_tx_slot *slot;

    if (transport == NULL || buffer == NULL || length == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    *length = 0U;
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }

    if (transport->tx_priority_count != 0U) {
        slot = &transport->tx_priority[transport->tx_priority_head];
    } else if (transport->tx_diagnostic_count != 0U) {
        slot = &transport->tx_diagnostic[transport->tx_diagnostic_head];
    } else if (transport->tx_status_count != 0U) {
        slot = &transport->tx_status[transport->tx_status_head];
    } else {
        return HOST_TRANSPORT_ERR_TX_EMPTY;
    }

    if (capacity < slot->length) {
        return HOST_TRANSPORT_ERR_BUFFER_TOO_SMALL;
    }

    if (transport->tx_priority_count != 0U) {
        tx_queue_pop(transport->tx_priority,
                     HOST_TRANSPORT_TX_PRIORITY_CAPACITY,
                     &transport->tx_priority_head,
                     &transport->tx_priority_count,
                     buffer,
                     length);
    } else if (transport->tx_diagnostic_count != 0U) {
        tx_queue_pop(transport->tx_diagnostic,
                     HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY,
                     &transport->tx_diagnostic_head,
                     &transport->tx_diagnostic_count,
                     buffer,
                     length);
    } else {
        tx_queue_pop(transport->tx_status,
                     HOST_TRANSPORT_TX_STATUS_CAPACITY,
                     &transport->tx_status_head,
                     &transport->tx_status_count,
                     buffer,
                     length);
    }
    return HOST_TRANSPORT_OK;
}

int host_transport_drop_status_queue(struct host_transport *transport,
                                     size_t *dropped)
{
    if (transport == NULL || dropped == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    *dropped = 0U;
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }

    *dropped = transport->tx_status_count;
    transport->tx_status_head = 0U;
    transport->tx_status_tail = 0U;
    transport->tx_status_count = 0U;
    return HOST_TRANSPORT_OK;
}

int host_transport_get_queue_status(
    const struct host_transport *transport,
    struct host_transport_queue_status *status)
{
    if (transport == NULL || status == NULL) {
        return HOST_TRANSPORT_ERR_INVALID_ARGUMENT;
    }
    if (!transport_is_ready(transport)) {
        return HOST_TRANSPORT_ERR_NOT_INITIALIZED;
    }

    status->rx_count = transport->rx_count;
    status->rx_capacity = HOST_TRANSPORT_RX_FRAME_CAPACITY;
    status->rx_dropped_frames = transport->rx_dropped_frames;
    status->last_rx_protocol_error = transport->last_rx_protocol_error;
    status->tx_priority_count = transport->tx_priority_count;
    status->tx_priority_capacity = HOST_TRANSPORT_TX_PRIORITY_CAPACITY;
    status->tx_diagnostic_count = transport->tx_diagnostic_count;
    status->tx_diagnostic_capacity = HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY;
    status->tx_status_count = transport->tx_status_count;
    status->tx_status_capacity = HOST_TRANSPORT_TX_STATUS_CAPACITY;
    status->tx_status_dropped_frames = transport->tx_status_dropped_frames;
    return HOST_TRANSPORT_OK;
}
