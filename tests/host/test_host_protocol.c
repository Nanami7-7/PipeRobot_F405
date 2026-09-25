#include <stdio.h>
#include <string.h>

#include "host_protocol.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct frame_capture {
    unsigned count;
    struct host_protocol_frame frames[4];
};

static int capture_frame(const struct host_protocol_frame *frame, void *context)
{
    struct frame_capture *capture = (struct frame_capture *)context;

    if (capture == NULL || frame == NULL || capture->count >= 4U) {
        return 1;
    }
    capture->frames[capture->count] = *frame;
    ++capture->count;
    return 0;
}

static int encode_frame(uint8_t *buffer,
                        size_t capacity,
                        uint8_t type,
                        uint16_t sequence,
                        uint8_t command,
                        uint8_t axis,
                        const uint8_t *payload,
                        uint16_t payload_length,
                        size_t *length)
{
    struct host_protocol_frame frame;

    if (payload_length > HOST_PROTOCOL_MAX_PAYLOAD ||
        (payload_length != 0U && payload == NULL)) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    host_protocol_frame_init(&frame, type, sequence, command, axis);
    frame.payload_length = payload_length;
    if (payload_length != 0U) {
        memcpy(frame.payload, payload, payload_length);
    }
    return host_protocol_encode(&frame, buffer, capacity, length);
}

static int test_crc_and_encode_decode(void)
{
    static const uint8_t crc_input[] = "123456789";
    uint8_t payload[8] = {0U};
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    struct host_protocol_frame decoded;
    size_t length = 0U;
    int64_t position = -1234567890123LL;
    int64_t decoded_position = 0;
    uint16_t expected_crc;
    uint16_t encoded_crc;

    CHECK(host_protocol_crc16_modbus(crc_input, sizeof(crc_input) - 1U) == 0x4B37U);
    CHECK(host_protocol_payload_write_i64(payload, sizeof(payload), 0U, position) ==
          HOST_PROTOCOL_OK);
    CHECK(encode_frame(buffer, sizeof(buffer), HOST_PROTOCOL_TYPE_REQUEST, 0x1234U,
                       HOST_PROTOCOL_CMD_MOVE_RELATIVE, 1U, payload, sizeof(payload),
                       &length) == HOST_PROTOCOL_OK);
    CHECK(length == HOST_PROTOCOL_FIXED_OVERHEAD + sizeof(payload));
    CHECK(buffer[0] == 0xA5U && buffer[1] == 0x5AU);
    CHECK(buffer[2] == HOST_PROTOCOL_VERSION);
    CHECK(buffer[3] == HOST_PROTOCOL_TYPE_REQUEST);
    CHECK(buffer[4] == 0x34U && buffer[5] == 0x12U);
    CHECK(buffer[6] == HOST_PROTOCOL_CMD_MOVE_RELATIVE && buffer[7] == 1U);
    CHECK(buffer[8] == 8U && buffer[9] == 0U);
    expected_crc = host_protocol_crc16_modbus(&buffer[2], length - 4U);
    encoded_crc = (uint16_t)buffer[length - 2U] |
                  ((uint16_t)buffer[length - 1U] << 8U);
    CHECK(encoded_crc == expected_crc);

    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.version == HOST_PROTOCOL_VERSION);
    CHECK(decoded.type == HOST_PROTOCOL_TYPE_REQUEST);
    CHECK(decoded.sequence == 0x1234U);
    CHECK(decoded.command == HOST_PROTOCOL_CMD_MOVE_RELATIVE);
    CHECK(decoded.axis == 1U);
    CHECK(decoded.payload_length == sizeof(payload));
    CHECK(host_protocol_payload_read_i64(decoded.payload, decoded.payload_length,
                                         0U, &decoded_position) == HOST_PROTOCOL_OK);
    CHECK(decoded_position == position);
    return 0;
}

static int test_mode_frames_and_heartbeat(void)
{
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t payload[3] = {0U, 0U, HOST_PROTOCOL_MODE_PP};
    uint8_t set_mode_payload[1] = {HOST_PROTOCOL_MODE_PV};
    struct host_protocol_frame frame;
    struct host_protocol_frame decoded;
    uint16_t result = 0U;
    uint8_t mode = 0U;
    size_t length = 0U;

    CHECK(encode_frame(buffer, sizeof(buffer), HOST_PROTOCOL_TYPE_REQUEST, 7U,
                       HOST_PROTOCOL_CMD_SET_MODE, 2U, set_mode_payload,
                       sizeof(set_mode_payload), &length) == HOST_PROTOCOL_OK);
    CHECK(length == HOST_PROTOCOL_FIXED_OVERHEAD + 1U);
    CHECK(buffer[6] == HOST_PROTOCOL_CMD_SET_MODE && buffer[7] == 2U);
    CHECK(buffer[8] == 1U && buffer[9] == 0U);
    CHECK(buffer[10] == HOST_PROTOCOL_MODE_PV);

    CHECK(encode_frame(buffer, sizeof(buffer), HOST_PROTOCOL_TYPE_RESPONSE, 7U,
                       HOST_PROTOCOL_CMD_GET_MODE, 2U, payload, sizeof(payload),
                       &length) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(decoded.payload, decoded.payload_length, 0U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u8(decoded.payload, decoded.payload_length, 2U,
                                        &mode) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(mode == HOST_PROTOCOL_MODE_PP);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 8U,
                             HOST_PROTOCOL_CMD_HEARTBEAT, 0U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) == HOST_PROTOCOL_OK);
    CHECK(length == HOST_PROTOCOL_MIN_FRAME_SIZE);
    frame.type = HOST_PROTOCOL_TYPE_RESPONSE;
    frame.payload_length = 2U;
    frame.payload[0] = 0U;
    frame.payload[1] = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_COMMAND);
    return 0;
}

static int test_payload_access_helpers(void)
{
    uint8_t payload[32] = {0U};
    uint8_t value8 = 0U;
    uint16_t value16 = 0U;
    uint32_t value32 = 0U;
    int32_t signed32 = 0;
    int64_t signed64 = 0;

    CHECK(host_protocol_payload_write_u8(payload, sizeof(payload), 0U, 0xABU) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(payload, sizeof(payload), 1U, 0x1234U) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u32(payload, sizeof(payload), 3U, 0x89ABCDEFU) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_i32(payload, sizeof(payload), 7U, -2) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_i64(payload, sizeof(payload), 11U,
                                          -0x102030405060708LL) == HOST_PROTOCOL_OK);

    CHECK(host_protocol_payload_read_u8(payload, sizeof(payload), 0U, &value8) ==
          HOST_PROTOCOL_OK);
    CHECK(value8 == 0xABU);
    CHECK(host_protocol_payload_read_u16(payload, sizeof(payload), 1U, &value16) ==
          HOST_PROTOCOL_OK);
    CHECK(value16 == 0x1234U);
    CHECK(host_protocol_payload_read_u32(payload, sizeof(payload), 3U, &value32) ==
          HOST_PROTOCOL_OK);
    CHECK(value32 == 0x89ABCDEFU);
    CHECK(host_protocol_payload_read_i32(payload, sizeof(payload), 7U, &signed32) ==
          HOST_PROTOCOL_OK);
    CHECK(signed32 == -2);
    CHECK(host_protocol_payload_read_i64(payload, sizeof(payload), 11U, &signed64) ==
          HOST_PROTOCOL_OK);
    CHECK(signed64 == -0x102030405060708LL);

    CHECK(host_protocol_payload_read_u16(payload, 2U, 1U, &value16) ==
          HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_i64(payload, sizeof(payload), 25U, 1) ==
          HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_i64(NULL, 0U, 0U, 1) ==
          HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(host_protocol_payload_read_u8(payload, sizeof(payload), 0U, NULL) ==
          HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    return 0;
}

static int test_incremental_parser(void)
{
    static const uint8_t first_payload[] = {0x01U, 0x02U, 0x03U, 0x04U};
    static const uint8_t second_payload[] = {HOST_PROTOCOL_MODE_POSITION};
    uint8_t first[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t second[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t joined[HOST_PROTOCOL_MAX_FRAME_SIZE * 2U];
    struct host_protocol_parser parser;
    struct frame_capture capture = {0U};
    size_t first_length = 0U;
    size_t second_length = 0U;

    CHECK(encode_frame(first, sizeof(first), HOST_PROTOCOL_TYPE_REQUEST, 10U,
                       HOST_PROTOCOL_CMD_SET_VELOCITY, 1U, first_payload,
                       sizeof(first_payload), &first_length) == HOST_PROTOCOL_OK);
    CHECK(encode_frame(second, sizeof(second), HOST_PROTOCOL_TYPE_REQUEST, 11U,
                       HOST_PROTOCOL_CMD_SET_MODE, 2U, second_payload,
                       sizeof(second_payload), &second_length) == HOST_PROTOCOL_OK);
    memcpy(joined, first, first_length);
    memcpy(&joined[first_length], second, second_length);

    host_protocol_parser_init(&parser);
    CHECK(host_protocol_parser_feed(&parser, joined, 3U, capture_frame, &capture) ==
          HOST_PROTOCOL_OK);
    CHECK(parser.decoded_frames == 0U && capture.count == 0U);
    CHECK(host_protocol_parser_feed(&parser, &joined[3U],
                                    first_length + second_length - 3U,
                                    capture_frame, &capture) == HOST_PROTOCOL_OK);
    CHECK(parser.decoded_frames == 2U && capture.count == 2U);
    CHECK(capture.frames[0].sequence == 10U);
    CHECK(capture.frames[0].command == HOST_PROTOCOL_CMD_SET_VELOCITY);
    CHECK(capture.frames[0].axis == 1U);
    CHECK(capture.frames[1].sequence == 11U);
    CHECK(capture.frames[1].command == HOST_PROTOCOL_CMD_SET_MODE);
    CHECK(capture.frames[1].axis == 2U);
    CHECK(capture.frames[1].payload[0] == HOST_PROTOCOL_MODE_POSITION);
    CHECK(parser.last_error == HOST_PROTOCOL_OK);
    return 0;
}

static int test_parser_discards_bad_crc_and_resynchronizes(void)
{
    uint8_t bad[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t good[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t joined[HOST_PROTOCOL_MAX_FRAME_SIZE * 2U];
    struct host_protocol_parser parser;
    struct frame_capture capture = {0U};
    size_t bad_length = 0U;
    size_t good_length = 0U;

    CHECK(encode_frame(bad, sizeof(bad), HOST_PROTOCOL_TYPE_REQUEST, 20U,
                       HOST_PROTOCOL_CMD_GET_STATUS, 1U, NULL, 0U,
                       &bad_length) == HOST_PROTOCOL_OK);
    CHECK(encode_frame(good, sizeof(good), HOST_PROTOCOL_TYPE_REQUEST, 21U,
                       HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 0U, NULL, 0U,
                       &good_length) == HOST_PROTOCOL_OK);
    bad[bad_length - 1U] ^= 0x01U;
    memcpy(joined, bad, bad_length);
    memcpy(&joined[bad_length], good, good_length);

    host_protocol_parser_init(&parser);
    CHECK(host_protocol_parser_feed(&parser, joined, bad_length + good_length,
                                    capture_frame, &capture) == HOST_PROTOCOL_ERR_CRC);
    CHECK(parser.decoded_frames == 1U && capture.count == 1U);
    CHECK(capture.frames[0].sequence == 21U);
    CHECK(capture.frames[0].command == HOST_PROTOCOL_CMD_GET_DEVICE_INFO);
    CHECK(parser.last_error == HOST_PROTOCOL_ERR_CRC);
    CHECK(parser.invalid_frames == 1U);
    return 0;
}

static int test_parser_discards_bad_length_and_noise(void)
{
    uint8_t malformed[10] = {
        0xA5U, 0x5AU, HOST_PROTOCOL_VERSION, HOST_PROTOCOL_TYPE_REQUEST,
        0x00U, 0x00U, HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 0x00U,
        0xFFU, 0xFFU
    };
    uint8_t good[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t joined[10U + HOST_PROTOCOL_MAX_FRAME_SIZE + 3U];
    struct host_protocol_parser parser;
    struct frame_capture capture = {0U};
    size_t good_length = 0U;

    CHECK(encode_frame(good, sizeof(good), HOST_PROTOCOL_TYPE_REQUEST, 31U,
                       HOST_PROTOCOL_CMD_HEARTBEAT, 0U, NULL, 0U,
                       &good_length) == HOST_PROTOCOL_OK);
    joined[0] = 0x00U;
    joined[1] = 0x11U;
    joined[2] = 0xA4U;
    memcpy(&joined[3U], malformed, sizeof(malformed));
    memcpy(&joined[3U + sizeof(malformed)], good, good_length);

    host_protocol_parser_init(&parser);
    CHECK(host_protocol_parser_feed(&parser, joined, 3U + sizeof(malformed) + good_length,
                                    capture_frame, &capture) == HOST_PROTOCOL_ERR_INVALID_LENGTH);
    CHECK(parser.decoded_frames == 1U && capture.count == 1U);
    CHECK(capture.frames[0].sequence == 31U);
    CHECK(capture.frames[0].command == HOST_PROTOCOL_CMD_HEARTBEAT);
    CHECK(parser.invalid_frames >= 1U);
    CHECK(parser.discarded_bytes >= 3U);
    return 0;
}

static int test_status_and_response_contracts(void)
{
    uint8_t status_payload[40] = {0U};
    uint8_t mode_error_payload[2] = {0x07U, 0x00U};
    uint8_t mode_success_payload[3] = {0x00U, 0x00U, HOST_PROTOCOL_MODE_POSITION};
    uint8_t info_payload[7] = {0x00U, 0x00U, 1U, 0x34U, 0x12U, 0x78U, 0x56U};
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    struct host_protocol_frame frame;
    size_t length = 0U;

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_STATUS, 100U,
                             HOST_PROTOCOL_CMD_GET_STATUS, 3U);
    frame.payload_length = sizeof(status_payload);
    memcpy(frame.payload, status_payload, sizeof(status_payload));
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) == HOST_PROTOCOL_OK);
    CHECK(length == HOST_PROTOCOL_FIXED_OVERHEAD + sizeof(status_payload));

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 100U,
                             HOST_PROTOCOL_CMD_GET_STATUS, 3U);
    frame.payload_length = 2U;
    frame.payload[0] = (uint8_t)(HOST_PROTOCOL_RESULT_BUSY & 0xFFU);
    frame.payload[1] = (uint8_t)(HOST_PROTOCOL_RESULT_BUSY >> 8U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    frame.payload[0] = (uint8_t)(HOST_PROTOCOL_RESULT_OK & 0xFFU);
    frame.payload[1] = (uint8_t)(HOST_PROTOCOL_RESULT_OK >> 8U);
    CHECK(host_protocol_validate_frame(&frame) ==
          HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 100U,
                             HOST_PROTOCOL_CMD_STOP_ALL, 0U);
    frame.payload_length = 2U;
    frame.payload[0] =
        (uint8_t)(HOST_PROTOCOL_RESULT_COMMAND_CANCELLED & 0xFFU);
    frame.payload[1] =
        (uint8_t)(HOST_PROTOCOL_RESULT_COMMAND_CANCELLED >> 8U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 101U,
                             HOST_PROTOCOL_CMD_GET_MODE, 1U);
    frame.payload_length = sizeof(mode_error_payload);
    memcpy(frame.payload, mode_error_payload, sizeof(mode_error_payload));
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload_length = sizeof(mode_success_payload);
    memcpy(frame.payload, mode_success_payload, sizeof(mode_success_payload));
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 102U,
                             HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 0U);
    frame.payload_length = sizeof(info_payload);
    memcpy(frame.payload, info_payload, sizeof(info_payload));
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    return 0;
}

static int test_validation_and_buffer_errors(void)
{
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint8_t payload[HOST_PROTOCOL_MAX_PAYLOAD + 1U] = {0U};
    size_t encoded_length = 99U;
    struct host_protocol_frame frame;

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 1U,
                             HOST_PROTOCOL_CMD_HEARTBEAT, 0U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_encode(&frame, encoded, HOST_PROTOCOL_MIN_FRAME_SIZE - 1U,
                               &encoded_length) == HOST_PROTOCOL_ERR_BUFFER_TOO_SMALL);
    CHECK(encoded_length == 0U);

    frame.payload_length = HOST_PROTOCOL_MAX_PAYLOAD + 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_LENGTH);
    CHECK(host_protocol_frame_size(&frame) == 0U);
    CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &encoded_length) ==
          HOST_PROTOCOL_ERR_INVALID_LENGTH);

    CHECK(host_protocol_encode(NULL, encoded, sizeof(encoded), &encoded_length) ==
          HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(host_protocol_decode(NULL, 0U, &frame) == HOST_PROTOCOL_ERR_INVALID_ARGUMENT);
    CHECK(host_protocol_crc16_modbus(NULL, 1U) == 0U);
    CHECK(host_protocol_payload_write_u8(payload, sizeof(payload), 0U, 1U) ==
          HOST_PROTOCOL_OK);
    return 0;
}

static int test_unknown_request_and_response_contracts(void)
{
    struct host_protocol_frame frame;

    /* 未知请求只要基础字段合法，就交给业务层返回 UNKNOWN_COMMAND。 */
    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 200U,
                             0x7EU, 0U);
    frame.payload_length = 3U;
    frame.payload[0] = 0x11U;
    frame.payload[1] = 0x22U;
    frame.payload[2] = 0x33U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    /* 未知命令响应只允许携带 result:u16。 */
    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 200U,
                             0x7EU, 0U);
    frame.payload_length = 2U;
    frame.payload[0] = 0x03U;
    frame.payload[1] = 0x00U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    frame.payload_length = 3U;
    CHECK(host_protocol_validate_frame(&frame) ==
          HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    frame.type = HOST_PROTOCOL_TYPE_REQUEST;
    frame.axis = 4U;
    frame.payload_length = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);
    return 0;
}

int main(void)
{
    CHECK(test_crc_and_encode_decode() == 0);
    CHECK(test_mode_frames_and_heartbeat() == 0);
    CHECK(test_payload_access_helpers() == 0);
    CHECK(test_incremental_parser() == 0);
    CHECK(test_parser_discards_bad_crc_and_resynchronizes() == 0);
    CHECK(test_parser_discards_bad_length_and_noise() == 0);
    CHECK(test_status_and_response_contracts() == 0);
    CHECK(test_validation_and_buffer_errors() == 0);
    CHECK(test_unknown_request_and_response_contracts() == 0);
    puts("host protocol tests passed");
    return 0;
}
