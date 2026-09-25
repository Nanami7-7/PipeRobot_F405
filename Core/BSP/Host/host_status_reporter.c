/**
 * @file    host_status_reporter.c
 * @brief   V1 type=0x82 电机状态主动上报帧生成。
 */
#include "host_status_reporter.h"

#include <string.h>

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & UINT16_C(0x00FF));
    data[1] = (uint8_t)((value >> 8U) & UINT16_C(0x00FF));
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & UINT32_C(0x000000FF));
    data[1] = (uint8_t)((value >> 8U) & UINT32_C(0x000000FF));
    data[2] = (uint8_t)((value >> 16U) & UINT32_C(0x000000FF));
    data[3] = (uint8_t)((value >> 24U) & UINT32_C(0x000000FF));
}

static void write_i32_le(uint8_t *data, int32_t value)
{
    write_u32_le(data, (uint32_t)value);
}

static void write_i64_le(uint8_t *data, int64_t value)
{
    uint64_t raw = (uint64_t)value;
    unsigned index;

    for (index = 0U; index < 8U; ++index) {
        data[index] = (uint8_t)((raw >> (index * 8U)) & UINT64_C(0xFF));
    }
}

static uint16_t normalized_data_valid(uint16_t data_valid)
{
    return (uint16_t)(data_valid & HOST_STATUS_REPORTER_DATA_VALID_MASK);
}

static uint16_t normalized_state_valid(
    const struct host_status_reporter_snapshot *snapshot)
{
    uint16_t state_valid =
        (uint16_t)(snapshot->state_valid & HOST_STATUS_REPORTER_STATE_MASK);

    /* bit5 的唯一来源是 watchdog_state_valid/watchdog_latched。 */
    state_valid = (uint16_t)(state_valid &
                             (uint16_t)~HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED);
    if (snapshot->watchdog_state_valid) {
        state_valid = (uint16_t)(state_valid |
                                 HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED);
    }
    return state_valid;
}

static uint16_t normalized_state_flags(
    const struct host_status_reporter_snapshot *snapshot,
    uint16_t state_valid)
{
    uint16_t state_flags =
        (uint16_t)(snapshot->state_flags & HOST_STATUS_REPORTER_STATE_MASK);

    /* 无效状态位不得在线上携带可被误读的 1。 */
    state_flags = (uint16_t)(state_flags & state_valid);
    state_flags = (uint16_t)(state_flags &
                             (uint16_t)~HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED);
    if (snapshot->watchdog_state_valid && snapshot->watchdog_latched) {
        state_flags = (uint16_t)(state_flags |
                                 HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED);
    }
    return state_flags;
}

static void write_status_payload(
    uint8_t *payload,
    const struct host_status_reporter_snapshot *snapshot)
{
    uint16_t data_valid = normalized_data_valid(snapshot->data_valid);
    uint16_t state_valid = normalized_state_valid(snapshot);
    uint16_t state_flags = normalized_state_flags(snapshot, state_valid);

    memset(payload, 0, HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE);
    write_u16_le(&payload[0], snapshot->result);
    write_u16_le(&payload[2], data_valid);
    write_u16_le(&payload[4], state_valid);
    write_u16_le(&payload[6], state_flags);

    if ((data_valid & HOST_STATUS_REPORTER_DATA_VALID_ALARM) != 0U) {
        write_u32_le(&payload[8], snapshot->alarm_code);
    }
    if ((data_valid & HOST_STATUS_REPORTER_DATA_VALID_POSITION) != 0U) {
        write_i64_le(&payload[12], snapshot->position);
    }
    if ((data_valid & HOST_STATUS_REPORTER_DATA_VALID_ENCODER_POSITION) != 0U) {
        write_i64_le(&payload[20], snapshot->encoder_position);
    }
    if ((data_valid & HOST_STATUS_REPORTER_DATA_VALID_VELOCITY) != 0U) {
        write_i32_le(&payload[28], snapshot->velocity);
    }
    if ((data_valid & HOST_STATUS_REPORTER_DATA_VALID_CURRENT) != 0U) {
        write_i32_le(&payload[32], snapshot->current_raw);
    }
    if ((data_valid & HOST_STATUS_REPORTER_DATA_VALID_TEMPERATURE) != 0U) {
        write_i32_le(&payload[36], snapshot->temperature_raw);
    }
}

int host_status_reporter_build_payload(
    const struct host_status_reporter_snapshot *snapshot,
    uint8_t *payload,
    size_t capacity)
{
    if (snapshot == NULL || payload == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (capacity < HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE) {
        return HOST_PROTOCOL_ERR_BUFFER_TOO_SMALL;
    }

    write_status_payload(payload, snapshot);
    return HOST_PROTOCOL_OK;
}

int host_status_reporter_build_frame(
    uint16_t sequence,
    uint8_t axis,
    const struct host_status_reporter_snapshot *snapshot,
    struct host_protocol_frame *frame)
{
    int ret;

    if (snapshot == NULL || frame == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (axis < 1U || axis > 3U) {
        return HOST_PROTOCOL_ERR_INVALID_AXIS;
    }

    host_protocol_frame_init(frame, HOST_PROTOCOL_TYPE_STATUS, sequence,
                             HOST_PROTOCOL_CMD_GET_STATUS, axis);
    frame->payload_length = HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE;
    ret = host_status_reporter_build_payload(snapshot, frame->payload,
                                             sizeof(frame->payload));
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    return host_protocol_validate_frame(frame);
}

int host_status_reporter_encode(
    uint16_t sequence,
    uint8_t axis,
    const struct host_status_reporter_snapshot *snapshot,
    uint8_t *buffer,
    size_t capacity,
    size_t *encoded_length)
{
    struct host_protocol_frame frame;
    int ret;

    if (encoded_length == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    *encoded_length = 0U;
    if (buffer == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    ret = host_status_reporter_build_frame(sequence, axis, snapshot, &frame);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    return host_protocol_encode(&frame, buffer, capacity, encoded_length);
}