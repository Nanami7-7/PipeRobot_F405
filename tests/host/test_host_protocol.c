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

static int test_extended_commands_encode_decode(void)
{
    static const uint8_t zero_payload_commands[] = {
        HOST_PROTOCOL_CMD_AUX_FORWARD,
        HOST_PROTOCOL_CMD_AUX_REVERSE,
        HOST_PROTOCOL_CMD_AUX_STOP,
        HOST_PROTOCOL_CMD_GET_AUX_STATUS
    };
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    struct host_protocol_frame frame;
    struct host_protocol_frame decoded;
    size_t length = 0U;
    size_t index;
    uint16_t value = 0U;
    uint32_t value32 = 0U;

    CHECK(HOST_PROTOCOL_TYPE_DIAGNOSTIC == 0x83U);
    CHECK(HOST_PROTOCOL_CMD_AUX_FORWARD == 0x70U);
    CHECK(HOST_PROTOCOL_CMD_AUX_REVERSE == 0x71U);
    CHECK(HOST_PROTOCOL_CMD_AUX_STOP == 0x72U);
    CHECK(HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET == 0x73U);
    CHECK(HOST_PROTOCOL_CMD_GET_AUX_STATUS == 0x74U);
    CHECK(HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC == 0x80U);
    CHECK(HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC == 0x81U);
    CHECK(HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC == 0x82U);
    CHECK(HOST_PROTOCOL_RESULT_STORAGE == 0x0013U);
    CHECK(HOST_PROTOCOL_RESULT_NOT_CONFIGURED == 0x0014U);

    for (index = 0U; index < sizeof(zero_payload_commands); ++index) {
        host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST,
                                 (uint16_t)(0x4000U + index),
                                 zero_payload_commands[index], 0U);
        CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
        CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
              HOST_PROTOCOL_OK);
        CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
        CHECK(decoded.command == zero_payload_commands[index]);
        CHECK(decoded.axis == 0U);
        CHECK(decoded.payload_length == 0U);
    }

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 0x1234U,
                             HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET, 0U);
    frame.payload_length = HOST_PROTOCOL_CAMERA_LIGHT_SET_REQUEST_LENGTH;
    frame.payload[0] = 1U;
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(buffer[4] == 0x34U && buffer[5] == 0x12U);
    CHECK(buffer[8] == 1U && buffer[9] == 0U);
    CHECK(buffer[10] == 1U);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.command == HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET);
    CHECK(decoded.payload_length == 1U && decoded.payload[0] == 1U);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 0x2001U,
                             HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC, 0U);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH;
    frame.payload[0] = 0x01U;
    frame.payload[1] = 0x00U;
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(buffer[8] == 0x02U && buffer[9] == 0x00U);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.command == HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC);
    CHECK(decoded.payload[0] == 0x01U && decoded.payload[1] == 0x00U);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 0x2002U,
                             HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC, 0U);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_ACK_REQUEST_LENGTH;
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 0U,
                                          0x1234U) == HOST_PROTOCOL_OK);
    frame.payload[2] = 0x00U;
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 3U,
                                          1U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(decoded.payload, decoded.payload_length, 0U,
                                         &value) == HOST_PROTOCOL_OK);
    CHECK(value == 0x1234U);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 0x2003U,
                             HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC, 0U);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH;
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 0U,
                                          0x1234U) == HOST_PROTOCOL_OK);
    frame.payload[2] = 0x00U;
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.payload[0] == 0x34U && decoded.payload[1] == 0x12U);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 0x2201U,
                             HOST_PROTOCOL_CMD_GET_AUX_STATUS, 0U);
    frame.payload_length = HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH;
    CHECK(host_protocol_payload_write_u16(
              frame.payload, frame.payload_length, 0U,
              HOST_PROTOCOL_RESULT_OK) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u32(frame.payload, frame.payload_length, 2U,
                                          0x11223344U) == HOST_PROTOCOL_OK);
    frame.payload[6] = 0xA5U;
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(buffer[10] == 0x00U && buffer[11] == 0x00U);
    CHECK(buffer[12] == 0x44U && buffer[13] == 0x33U &&
          buffer[14] == 0x22U && buffer[15] == 0x11U);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u32(decoded.payload, decoded.payload_length, 2U,
                                         &value32) == HOST_PROTOCOL_OK);
    CHECK(value32 == 0x11223344U);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 0x2202U,
                             HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC, 0U);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_RESPONSE_LENGTH;
    CHECK(host_protocol_payload_write_u16(
              frame.payload, frame.payload_length, 0U,
              HOST_PROTOCOL_RESULT_OK) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 2U,
                                          0x1234U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 4U,
                                          3U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 6U,
                                          60U) == HOST_PROTOCOL_OK);
    frame.payload[8] = HOST_PROTOCOL_DIAGNOSTIC_RECORD_KIND_EVENT;
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(buffer[12] == 0x34U && buffer[13] == 0x12U);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.type == HOST_PROTOCOL_TYPE_RESPONSE);
    CHECK(decoded.command == HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC);
    CHECK(host_protocol_payload_read_u16(decoded.payload, decoded.payload_length, 2U,
                                         &value) == HOST_PROTOCOL_OK);
    CHECK(value == 0x1234U);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_DIAGNOSTIC, 0x2203U,
                             HOST_PROTOCOL_DIAGNOSTIC_COMMAND, 0U);
    frame.payload_length = HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH + 2U;
    frame.payload[0] = HOST_PROTOCOL_DIAGNOSTIC_VERSION;
    frame.payload[1] = HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST;
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 2U,
                                          0x1234U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 4U,
                                          0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length, 6U,
                                          3U) == HOST_PROTOCOL_OK);
    frame.payload[8] = HOST_PROTOCOL_DIAGNOSTIC_RECORD_KIND_EVENT;
    frame.payload[9] = 2U;
    frame.payload[10] = 0x01U;
    frame.payload[11] = 0x00U;
    CHECK(host_protocol_encode(&frame, buffer, sizeof(buffer), &length) ==
          HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(buffer, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.type == HOST_PROTOCOL_TYPE_DIAGNOSTIC);
    CHECK(decoded.command == HOST_PROTOCOL_DIAGNOSTIC_COMMAND);
    CHECK(decoded.payload[10] == 0x01U && decoded.payload[11] == 0x00U);
    return 0;
}

static void init_valid_diagnostic_frame(struct host_protocol_frame *frame)
{
    host_protocol_frame_init(frame, HOST_PROTOCOL_TYPE_DIAGNOSTIC, 0x0305U,
                             HOST_PROTOCOL_DIAGNOSTIC_COMMAND, 0U);
    frame->payload_length = HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH + 2U;
    frame->payload[0] = HOST_PROTOCOL_DIAGNOSTIC_VERSION;
    frame->payload[1] = (uint8_t)(HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST |
                                  HOST_PROTOCOL_DIAGNOSTIC_FLAG_LAST);
    frame->payload[2] = 0x34U;
    frame->payload[3] = 0x12U;
    frame->payload[4] = 0U;
    frame->payload[5] = 0U;
    frame->payload[6] = 1U;
    frame->payload[7] = 0U;
    frame->payload[8] = HOST_PROTOCOL_DIAGNOSTIC_RECORD_KIND_EVENT;
    frame->payload[9] = 2U;
    frame->payload[10] = 0x01U;
    frame->payload[11] = 0x00U;
}

static int test_diagnostic_frame_contract(void)
{
    struct host_protocol_frame frame;

    init_valid_diagnostic_frame(&frame);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    frame.payload[0] = 2U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_VERSION);
    init_valid_diagnostic_frame(&frame);
    frame.payload[1] = 0x04U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[2] = 0U;
    frame.payload[3] = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[4] = 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[6] = 0U;
    frame.payload[7] = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[8] = 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[9] = (uint8_t)(HOST_PROTOCOL_DIAGNOSTIC_FRAGMENT_DATA_MAX + 1U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[1] = HOST_PROTOCOL_DIAGNOSTIC_FLAG_LAST;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload[1] = HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST;
    frame.payload[4] = 1U;
    frame.payload[6] = 2U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload_length = HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH + 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    return 0;
}

static int test_extended_command_payload_boundaries(void)
{
    struct host_protocol_frame frame;

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 300U,
                             HOST_PROTOCOL_CMD_AUX_FORWARD, 0U);
    frame.payload_length = 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = 0U;
    frame.axis = 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 301U,
                             HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET, 0U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_CAMERA_LIGHT_SET_REQUEST_LENGTH;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload_length += 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 302U,
                             HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC, 0U);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH + 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    frame.command = HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC;
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_ACK_REQUEST_LENGTH - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_ACK_REQUEST_LENGTH;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    frame.command = HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC;
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 303U,
                             HOST_PROTOCOL_CMD_GET_AUX_STATUS, 0U);
    frame.payload[0] = (uint8_t)(HOST_PROTOCOL_RESULT_OK & 0xFFU);
    frame.payload[1] = (uint8_t)(HOST_PROTOCOL_RESULT_OK >> 8U);
    frame.payload_length = HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload_length = HOST_PROTOCOL_RESULT_PAYLOAD_LENGTH;
    frame.payload[0] = (uint8_t)(HOST_PROTOCOL_RESULT_NOT_CONFIGURED & 0xFFU);
    frame.payload[1] = (uint8_t)(HOST_PROTOCOL_RESULT_NOT_CONFIGURED >> 8U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 304U,
                             HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC, 0U);
    frame.payload_length = HOST_PROTOCOL_RESULT_PAYLOAD_LENGTH;
    frame.payload[0] = (uint8_t)(HOST_PROTOCOL_RESULT_STORAGE & 0xFFU);
    frame.payload[1] = (uint8_t)(HOST_PROTOCOL_RESULT_STORAGE >> 8U);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload[0] = 0U;
    frame.payload[1] = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_RESPONSE_LENGTH - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_RESPONSE_LENGTH;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_DIAGNOSTIC, 305U,
                             HOST_PROTOCOL_DIAGNOSTIC_COMMAND, 0U);
    frame.payload_length = HOST_PROTOCOL_DIAGNOSTIC_MIN_PAYLOAD_LENGTH - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    init_valid_diagnostic_frame(&frame);
    frame.payload_length = HOST_PROTOCOL_MAX_PAYLOAD;
    frame.payload[9] = (uint8_t)(HOST_PROTOCOL_MAX_PAYLOAD -
                                 HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH);
    frame.payload[1] = HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST;
    frame.payload[6] = 2U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload_length = HOST_PROTOCOL_MAX_PAYLOAD - 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = HOST_PROTOCOL_MAX_PAYLOAD + 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_LENGTH);
    init_valid_diagnostic_frame(&frame);
    frame.axis = 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);
    frame.axis = 0U;
    frame.command = HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_COMMAND);

    /* New commands are strict, while an actually unknown request remains
     * accepted for dispatch-layer UNKNOWN_COMMAND compatibility. */
    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST, 306U, 0x7DU, 0U);
    frame.payload_length = HOST_PROTOCOL_MAX_PAYLOAD;
    memset(frame.payload, 0x5AU, frame.payload_length);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.axis = 4U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);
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

static int test_axis4_request_and_device_info_contracts(void)
{
    static const uint8_t supported[] = {
        HOST_PROTOCOL_CMD_ENABLE, HOST_PROTOCOL_CMD_DISABLE,
        HOST_PROTOCOL_CMD_STOP, HOST_PROTOCOL_CMD_SET_VELOCITY,
        HOST_PROTOCOL_CMD_SET_DC_OUTPUT, HOST_PROTOCOL_CMD_GET_STATUS,
        HOST_PROTOCOL_CMD_GET_DEVICE_INFO
    };
    static const uint8_t unsupported[] = {
        HOST_PROTOCOL_CMD_MOVE_RELATIVE,
        HOST_PROTOCOL_CMD_MOVE_ABSOLUTE, HOST_PROTOCOL_CMD_GET_MODE,
        HOST_PROTOCOL_CMD_SET_MODE
    };
    struct host_protocol_frame frame;
    struct host_protocol_frame decoded;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    unsigned index;

    for (index = 0U; index < sizeof(supported); ++index) {
        host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST,
                                 (uint16_t)(0x4100U + index), supported[index], 4U);
        if (frame.command == HOST_PROTOCOL_CMD_SET_VELOCITY) {
            frame.payload_length = 4U;
            CHECK(host_protocol_payload_write_i32(frame.payload, 4U, 0U, 1200) ==
                  HOST_PROTOCOL_OK);
        } else if (frame.command == HOST_PROTOCOL_CMD_SET_DC_OUTPUT) {
            frame.payload_length = HOST_PROTOCOL_DC_OUTPUT_REQUEST_LENGTH;
            frame.payload[0] = 1U;
            CHECK(host_protocol_payload_write_u16(
                      frame.payload, frame.payload_length, 1U, 1000U) ==
                  HOST_PROTOCOL_OK);
        }
        CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) ==
              HOST_PROTOCOL_OK);
        CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_OK);
        CHECK(decoded.axis == 4U && decoded.command == supported[index]);
        frame.axis = 5U;
        CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);
    }
    for (index = 0U; index < sizeof(unsupported); ++index) {
        host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_REQUEST,
                                 0x4200U, unsupported[index], 4U);
        if (frame.command == HOST_PROTOCOL_CMD_MOVE_RELATIVE ||
            frame.command == HOST_PROTOCOL_CMD_MOVE_ABSOLUTE) {
            frame.payload_length = 8U;
        } else if (frame.command == HOST_PROTOCOL_CMD_SET_MODE) {
            frame.payload_length = 1U;
            frame.payload[0] = HOST_PROTOCOL_MODE_POSITION;
        }
        CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);
        CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) ==
              HOST_PROTOCOL_ERR_INVALID_AXIS);
        CHECK(length == 0U);
    }

    /* Axis 4 GET_STATUS is a normal query; status responses use the 28-byte
     * command-output extension, with no measured RPM field. */
    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_STATUS, 0x4250U,
                             HOST_PROTOCOL_CMD_GET_STATUS, 4U);
    frame.payload_length = 28U;
    memset(frame.payload, 0, frame.payload_length);
    frame.payload[24U] = 1U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload[25U] = 0xE8U;
    frame.payload[26U] = 0x03U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    frame.payload[26U] = 0x04U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 0x4300U,
                             HOST_PROTOCOL_CMD_GET_DEVICE_INFO, 0U);
    frame.payload_length = 19U; /* result + count + four 4-byte entries */
    memset(frame.payload, 0, frame.payload_length);
    frame.payload[2] = 4U;
    for (index = 0U; index < 4U; ++index) {
        CHECK(host_protocol_payload_write_u16(frame.payload, frame.payload_length,
                                              (uint16_t)(3U + 4U * index),
                                              (uint16_t)(index + 1U)) == HOST_PROTOCOL_OK);
    }
    CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.payload_length == 19U && decoded.payload[2] == 4U);
    frame.payload[2] = 3U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    return 0;
}

static int test_stop_all_four_result_wire_contract(void)
{
    struct host_protocol_frame frame;
    struct host_protocol_frame decoded;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    uint16_t crc;

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_RESPONSE, 0x4400U,
                             HOST_PROTOCOL_CMD_STOP_ALL, 0U);
    frame.payload_length = 10U;
    memset(frame.payload, 0, frame.payload_length);
    CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.payload_length == 10U);

    /* A legacy, CRC-correct eight-byte STOP_ALL must not reach dispatch. */
    encoded[8] = 8U;
    length = HOST_PROTOCOL_FIXED_OVERHEAD + 8U;
    crc = host_protocol_crc16_modbus(&encoded[2], length - 4U);
    encoded[length - 2U] = (uint8_t)crc;
    encoded[length - 1U] = (uint8_t)(crc >> 8U);
    CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = 8U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);

    frame.payload_length = 10U;
    CHECK(host_protocol_payload_write_u16(frame.payload, 10U, 8U,
                                          HOST_PROTOCOL_RESULT_NOT_CONFIGURED) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_u16(frame.payload, 10U, 0U,
                                          HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.payload[8] == HOST_PROTOCOL_RESULT_NOT_CONFIGURED);
    frame.payload[8] = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    return 0;
}

static int test_axis4_status_flags_reserved_and_length_contract(void)
{
    static const struct {
        uint16_t offset;
        uint16_t invalid_value;
    } invalid_fields[] = {
        {2U, UINT16_C(0x0002)}, /* measured speed is reserved, never valid */
        {2U, UINT16_C(0x0010)},
        {4U, UINT16_C(0x0020)},
        {6U, UINT16_C(0x0020)},
        {12U, UINT16_C(0x0001)} /* reserved actual_rpm must remain zero */
    };
    struct host_protocol_frame frame;
    struct host_protocol_frame decoded;
    uint8_t encoded[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length = 0U;
    unsigned index;

    host_protocol_frame_init(&frame, HOST_PROTOCOL_TYPE_STATUS, 0x4500U,
                             HOST_PROTOCOL_CMD_GET_STATUS, 4U);
    frame.payload_length = 28U;
    memset(frame.payload, 0, frame.payload_length);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 2U, 0x000dU) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 4U, 0x001fU) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 6U, 0x0013U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u32(frame.payload, 28U, 16U, 24000U) == HOST_PROTOCOL_OK);
    frame.payload[24U] = 1U;
    frame.payload[25U] = 0xE8U;
    frame.payload[26U] = 0x03U;
    CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) == HOST_PROTOCOL_OK);
    CHECK(length == HOST_PROTOCOL_FIXED_OVERHEAD + 28U);
    CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_OK);
    CHECK(decoded.axis == 4U && decoded.payload_length == 28U);
    for (index = 0U; index < sizeof(invalid_fields) / sizeof(invalid_fields[0]); ++index) {
        struct host_protocol_frame invalid = frame;
        CHECK(host_protocol_payload_write_u16(invalid.payload, 28U,
                                              invalid_fields[index].offset,
                                              invalid_fields[index].invalid_value) == HOST_PROTOCOL_OK);
        CHECK(host_protocol_validate_frame(&invalid) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    }
    CHECK(host_protocol_payload_write_u32(frame.payload, 28U, 8U, 1200U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_u32(frame.payload, 28U, 8U, 0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 0U,
                                          HOST_PROTOCOL_RESULT_NOT_CONFIGURED) == HOST_PROTOCOL_OK);
    /* A non-OK axis4 status must not carry stale target/state/fault data. */
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 2U, 0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 4U, 0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 6U, 0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u32(frame.payload, 28U, 8U, 0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u32(frame.payload, 28U, 16U, 0U) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_write_u32(frame.payload, 28U, 20U, 0U) == HOST_PROTOCOL_OK);
    frame.payload[24U] = 0U;
    CHECK(host_protocol_payload_write_u16(frame.payload, 28U, 25U, 0U) == HOST_PROTOCOL_OK);
    frame.payload[27U] = 0U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_encode(&frame, encoded, sizeof(encoded), &length) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_decode(encoded, length, &decoded) == HOST_PROTOCOL_OK);
    frame.payload_length = 40U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.payload_length = 24U;
    frame.axis = 3U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_PAYLOAD);
    frame.axis = 5U;
    CHECK(host_protocol_validate_frame(&frame) == HOST_PROTOCOL_ERR_INVALID_AXIS);
    return 0;
}

int main(void)
{
    CHECK(test_axis4_request_and_device_info_contracts() == 0);
    CHECK(test_stop_all_four_result_wire_contract() == 0);
    CHECK(test_axis4_status_flags_reserved_and_length_contract() == 0);
    CHECK(test_crc_and_encode_decode() == 0);
    CHECK(test_mode_frames_and_heartbeat() == 0);
    CHECK(test_payload_access_helpers() == 0);
    CHECK(test_incremental_parser() == 0);
    CHECK(test_parser_discards_bad_crc_and_resynchronizes() == 0);
    CHECK(test_parser_discards_bad_length_and_noise() == 0);
    CHECK(test_status_and_response_contracts() == 0);
    CHECK(test_validation_and_buffer_errors() == 0);
    CHECK(test_unknown_request_and_response_contracts() == 0);
    CHECK(test_extended_commands_encode_decode() == 0);
    CHECK(test_diagnostic_frame_contract() == 0);
    CHECK(test_extended_command_payload_boundaries() == 0);
    puts("host protocol tests passed");
    return 0;
}
