#include <stdio.h>
#include <string.h>

#include "host_protocol.h"
#include "host_status_reporter.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static struct host_status_reporter_snapshot make_full_snapshot(void)
{
    struct host_status_reporter_snapshot snapshot;

    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.result = HOST_PROTOCOL_RESULT_OK;
    snapshot.data_valid = (uint16_t)(
        HOST_STATUS_REPORTER_DATA_VALID_POSITION |
        HOST_STATUS_REPORTER_DATA_VALID_ENCODER_POSITION |
        HOST_STATUS_REPORTER_DATA_VALID_VELOCITY |
        HOST_STATUS_REPORTER_DATA_VALID_CURRENT |
        HOST_STATUS_REPORTER_DATA_VALID_TEMPERATURE |
        HOST_STATUS_REPORTER_DATA_VALID_ALARM);
    snapshot.state_valid = (uint16_t)(
        HOST_STATUS_REPORTER_STATE_ENABLED |
        HOST_STATUS_REPORTER_STATE_RUNNING |
        HOST_STATUS_REPORTER_STATE_BUSY |
        HOST_STATUS_REPORTER_STATE_FAULT |
        HOST_STATUS_REPORTER_STATE_TARGET_REACHED);
    snapshot.state_flags = (uint16_t)(
        HOST_STATUS_REPORTER_STATE_ENABLED |
        HOST_STATUS_REPORTER_STATE_RUNNING |
        HOST_STATUS_REPORTER_STATE_BUSY);
    snapshot.alarm_code = 0x12345678U;
    snapshot.position = -250;
    snapshot.encoder_position = 9876543210LL;
    snapshot.velocity = -30000;
    snapshot.current_raw = 1234;
    snapshot.temperature_raw = 35;
    snapshot.watchdog_state_valid = true;
    snapshot.watchdog_latched = false;
    return snapshot;
}

static int test_build_frame_matches_status_contract(void)
{
    struct host_status_reporter_snapshot snapshot = make_full_snapshot();
    struct host_protocol_frame frame;
    struct host_protocol_frame decoded;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t encoded_length = 0U;
    uint16_t value_u16 = 0U;
    uint32_t value_u32 = 0U;
    int32_t value_i32 = 0;
    int64_t value_i64 = 0;

    CHECK(host_status_reporter_build_frame(0x1234U, 2U, &snapshot, &frame) ==
          HOST_PROTOCOL_OK);
    CHECK(frame.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(frame.sequence == 0x1234U);
    CHECK(frame.command == HOST_PROTOCOL_CMD_GET_STATUS);
    CHECK(frame.axis == 2U);
    CHECK(frame.payload_length == HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 0U,
                                         &value_u16) == HOST_PROTOCOL_OK);
    CHECK(value_u16 == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 2U,
                                         &value_u16) == HOST_PROTOCOL_OK);
    CHECK(value_u16 == 0x003FU);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 4U,
                                         &value_u16) == HOST_PROTOCOL_OK);
    CHECK(value_u16 == 0x003FU);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 6U,
                                         &value_u16) == HOST_PROTOCOL_OK);
    CHECK(value_u16 == 0x0007U);
    CHECK(host_protocol_payload_read_u32(frame.payload, frame.payload_length, 8U,
                                         &value_u32) == HOST_PROTOCOL_OK);
    CHECK(value_u32 == snapshot.alarm_code);
    CHECK(host_protocol_payload_read_i64(frame.payload, frame.payload_length, 12U,
                                         &value_i64) == HOST_PROTOCOL_OK);
    CHECK(value_i64 == snapshot.position);
    CHECK(host_protocol_payload_read_i64(frame.payload, frame.payload_length, 20U,
                                         &value_i64) == HOST_PROTOCOL_OK);
    CHECK(value_i64 == snapshot.encoder_position);
    CHECK(host_protocol_payload_read_i32(frame.payload, frame.payload_length, 28U,
                                         &value_i32) == HOST_PROTOCOL_OK);
    CHECK(value_i32 == snapshot.velocity);
    CHECK(host_protocol_payload_read_i32(frame.payload, frame.payload_length, 32U,
                                         &value_i32) == HOST_PROTOCOL_OK);
    CHECK(value_i32 == snapshot.current_raw);
    CHECK(host_protocol_payload_read_i32(frame.payload, frame.payload_length, 36U,
                                         &value_i32) == HOST_PROTOCOL_OK);
    CHECK(value_i32 == snapshot.temperature_raw);

    CHECK(host_status_reporter_encode(0x1234U, 2U, &snapshot, encoded,
                                      sizeof(encoded), &encoded_length) ==
          HOST_PROTOCOL_OK);
    CHECK(encoded_length == HOST_PROTOCOL_FIXED_OVERHEAD + 40U);
    CHECK(host_protocol_decode(encoded, encoded_length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.type == HOST_PROTOCOL_TYPE_STATUS);
    CHECK(decoded.command == HOST_PROTOCOL_CMD_GET_STATUS);
    CHECK(decoded.axis == 2U);
    CHECK(decoded.sequence == 0x1234U);
    CHECK(memcmp(decoded.payload, frame.payload, 40U) == 0);
    return 0;
}

static int test_invalid_fields_are_zeroed_and_flags_are_masked(void)
{
    struct host_status_reporter_snapshot snapshot;
    struct host_protocol_frame frame;
    uint16_t state_valid = 0U;
    uint16_t state_flags = 0U;
    uint16_t data_valid = 0U;
    uint32_t alarm = 0U;
    int64_t position = 0;
    int32_t velocity = 0;

    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.result = HOST_PROTOCOL_RESULT_COMMUNICATION;
    snapshot.data_valid = (uint16_t)(
        HOST_STATUS_REPORTER_DATA_VALID_POSITION | UINT16_C(0x8000));
    snapshot.state_valid = (uint16_t)(
        HOST_STATUS_REPORTER_STATE_ENABLED | UINT16_C(0x8000));
    snapshot.state_flags = (uint16_t)(
        HOST_STATUS_REPORTER_STATE_ENABLED |
        HOST_STATUS_REPORTER_STATE_RUNNING | UINT16_C(0x8000));
    snapshot.alarm_code = 0xFFFFFFFFU;
    snapshot.position = 123456;
    snapshot.encoder_position = 987654;
    snapshot.velocity = 321;
    snapshot.current_raw = 111;
    snapshot.temperature_raw = 222;
    snapshot.watchdog_state_valid = false;
    snapshot.watchdog_latched = true;

    CHECK(host_status_reporter_build_frame(9U, 1U, &snapshot, &frame) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 2U,
                                         &data_valid) == HOST_PROTOCOL_OK);
    CHECK(data_valid == HOST_STATUS_REPORTER_DATA_VALID_POSITION);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 4U,
                                         &state_valid) == HOST_PROTOCOL_OK);
    CHECK(state_valid == HOST_STATUS_REPORTER_STATE_ENABLED);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 6U,
                                         &state_flags) == HOST_PROTOCOL_OK);
    CHECK(state_flags == HOST_STATUS_REPORTER_STATE_ENABLED);
    CHECK(host_protocol_payload_read_u32(frame.payload, frame.payload_length, 8U,
                                         &alarm) == HOST_PROTOCOL_OK);
    CHECK(alarm == 0U);
    CHECK(host_protocol_payload_read_i64(frame.payload, frame.payload_length, 12U,
                                         &position) == HOST_PROTOCOL_OK);
    CHECK(position == snapshot.position);
    CHECK(host_protocol_payload_read_i64(frame.payload, frame.payload_length, 20U,
                                         &position) == HOST_PROTOCOL_OK);
    CHECK(position == 0);
    CHECK(host_protocol_payload_read_i32(frame.payload, frame.payload_length, 28U,
                                         &velocity) == HOST_PROTOCOL_OK);
    CHECK(velocity == 0);
    return 0;
}

static int test_watchdog_bit_is_owned_by_watchdog_input(void)
{
    struct host_status_reporter_snapshot snapshot = make_full_snapshot();
    struct host_protocol_frame frame;
    uint16_t state_valid = 0U;
    uint16_t state_flags = 0U;

    snapshot.state_valid = HOST_STATUS_REPORTER_STATE_ENABLED;
    snapshot.state_flags = HOST_STATUS_REPORTER_STATE_ENABLED;
    snapshot.watchdog_state_valid = true;
    snapshot.watchdog_latched = true;
    CHECK(host_status_reporter_build_frame(10U, 3U, &snapshot, &frame) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 4U,
                                         &state_valid) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 6U,
                                         &state_flags) == HOST_PROTOCOL_OK);
    CHECK((state_valid & HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED) != 0U);
    CHECK((state_flags & HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED) != 0U);

    snapshot.watchdog_latched = false;
    CHECK(host_status_reporter_build_frame(11U, 3U, &snapshot, &frame) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(frame.payload, frame.payload_length, 6U,
                                         &state_flags) == HOST_PROTOCOL_OK);
    CHECK((state_flags & HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED) == 0U);
    return 0;
}

static int test_invalid_arguments(void)
{
    struct host_status_reporter_snapshot snapshot = make_full_snapshot();
    struct host_protocol_frame frame;
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 123U;

    CHECK(host_status_reporter_build_frame(0U, 0U, &snapshot, &frame) ==
          HOST_PROTOCOL_ERR_INVALID_AXIS);
    CHECK(host_status_reporter_build_frame(0U, 4U, &snapshot, &frame) ==
          HOST_PROTOCOL_ERR_INVALID_AXIS);
    CHECK(host_status_reporter_build_frame(0U, 1U, NULL, &frame) ==
          HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(host_status_reporter_build_frame(0U, 1U, &snapshot, NULL) ==
          HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(host_status_reporter_encode(0U, 1U, &snapshot, NULL, sizeof(buffer),
                                      &length) == HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(host_status_reporter_encode(0U, 1U, &snapshot, buffer, sizeof(buffer),
                                      NULL) == HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(length == 0U);
    return 0;
}

int main(void)
{
    CHECK(test_build_frame_matches_status_contract() == 0);
    CHECK(test_invalid_fields_are_zeroed_and_flags_are_masked() == 0);
    CHECK(test_watchdog_bit_is_owned_by_watchdog_input() == 0);
    CHECK(test_invalid_arguments() == 0);
    printf("host_status_reporter tests passed\n");
    return 0;
}