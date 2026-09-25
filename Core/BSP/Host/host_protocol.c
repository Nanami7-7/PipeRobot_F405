/**
 * @file    host_protocol.c
 * @brief   上位机电机控制协议编解码、CRC 和增量解析实现。
 */
#include "host_protocol.h"

#include <stdbool.h>
#include <string.h>

#define HOST_PROTOCOL_FRAME_HEADER_0 0xA5U
#define HOST_PROTOCOL_FRAME_HEADER_1 0x5AU

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static uint64_t read_u64_le(const uint8_t *data)
{
    return (uint64_t)data[0] |
           ((uint64_t)data[1] << 8U) |
           ((uint64_t)data[2] << 16U) |
           ((uint64_t)data[3] << 24U) |
           ((uint64_t)data[4] << 32U) |
           ((uint64_t)data[5] << 40U) |
           ((uint64_t)data[6] << 48U) |
           ((uint64_t)data[7] << 56U);
}

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static void write_u64_le(uint8_t *data, uint64_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)((value >> 24U) & 0xFFU);
    data[4] = (uint8_t)((value >> 32U) & 0xFFU);
    data[5] = (uint8_t)((value >> 40U) & 0xFFU);
    data[6] = (uint8_t)((value >> 48U) & 0xFFU);
    data[7] = (uint8_t)((value >> 56U) & 0xFFU);
}

static bool command_is_known(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_GET_DEVICE_INFO:
    case HOST_PROTOCOL_CMD_HEARTBEAT:
    case HOST_PROTOCOL_CMD_CLEAR_WATCHDOG:
    case HOST_PROTOCOL_CMD_ENABLE:
    case HOST_PROTOCOL_CMD_DISABLE:
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
    case HOST_PROTOCOL_CMD_STOP:
    case HOST_PROTOCOL_CMD_STOP_ALL:
    case HOST_PROTOCOL_CMD_GET_STATUS:
    case HOST_PROTOCOL_CMD_GET_MODE:
    case HOST_PROTOCOL_CMD_SET_MODE:
        return true;
    default:
        return false;
    }
}

static bool axis_is_single(uint8_t axis)
{
    return axis >= 1U && axis <= 3U;
}

static int validate_request_contract(const struct host_protocol_frame *frame)
{
    uint16_t expected_length;

    switch (frame->command) {
    case HOST_PROTOCOL_CMD_GET_DEVICE_INFO:
        if (frame->axis > 3U) {
            return HOST_PROTOCOL_ERR_INVALID_AXIS;
        }
        expected_length = 0U;
        break;
    case HOST_PROTOCOL_CMD_HEARTBEAT:
    case HOST_PROTOCOL_CMD_CLEAR_WATCHDOG:
    case HOST_PROTOCOL_CMD_STOP_ALL:
        if (frame->axis != 0U) {
            return HOST_PROTOCOL_ERR_INVALID_AXIS;
        }
        expected_length = 0U;
        break;
    case HOST_PROTOCOL_CMD_ENABLE:
    case HOST_PROTOCOL_CMD_DISABLE:
    case HOST_PROTOCOL_CMD_STOP:
    case HOST_PROTOCOL_CMD_GET_STATUS:
    case HOST_PROTOCOL_CMD_GET_MODE:
        if (!axis_is_single(frame->axis)) {
            return HOST_PROTOCOL_ERR_INVALID_AXIS;
        }
        expected_length = 0U;
        break;
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
        if (!axis_is_single(frame->axis)) {
            return HOST_PROTOCOL_ERR_INVALID_AXIS;
        }
        expected_length = 8U;
        break;
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
        if (!axis_is_single(frame->axis)) {
            return HOST_PROTOCOL_ERR_INVALID_AXIS;
        }
        expected_length = 4U;
        break;
    case HOST_PROTOCOL_CMD_SET_MODE:
        if (!axis_is_single(frame->axis)) {
            return HOST_PROTOCOL_ERR_INVALID_AXIS;
        }
        expected_length = 1U;
        break;
    default:
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }

    if (frame->payload_length != expected_length) {
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    }
    return HOST_PROTOCOL_OK;
}

static int validate_response_payload(const struct host_protocol_frame *frame)
{
    uint16_t result;

    if (frame->command == HOST_PROTOCOL_CMD_HEARTBEAT) {
        /* HEARTBEAT 是单向请求，协议不定义对应响应。 */
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    if (frame->payload_length < 2U) {
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    }

    result = read_u16_le(frame->payload);
    switch (frame->command) {
    case HOST_PROTOCOL_CMD_GET_DEVICE_INFO:
        if (frame->payload_length == 2U) {
            return HOST_PROTOCOL_OK;
        }
        if (frame->payload_length < 3U) {
            return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        if (frame->payload_length !=
            (uint16_t)(3U + (uint16_t)frame->payload[2] * 4U)) {
            return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        return HOST_PROTOCOL_OK;
    case HOST_PROTOCOL_CMD_STOP_ALL:
        /* A STOP_ALL that already started keeps per-axis results. A queued
         * cancellation only returns its cancellation result. */
        if (frame->payload_length == 8U) {
            return HOST_PROTOCOL_OK;
        }
        if (frame->payload_length == 2U &&
            (result == HOST_PROTOCOL_RESULT_COMMAND_CANCELLED ||
             result == HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED)) {
            return HOST_PROTOCOL_OK;
        }
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    case HOST_PROTOCOL_CMD_GET_STATUS:
        /* Only a successful response carries a status block. */
        if (result == HOST_PROTOCOL_RESULT_OK) {
            return frame->payload_length == 40U
                       ? HOST_PROTOCOL_OK
                       : HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        return frame->payload_length == 2U
                   ? HOST_PROTOCOL_OK
                   : HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    case HOST_PROTOCOL_CMD_GET_MODE:
    case HOST_PROTOCOL_CMD_SET_MODE:
        if (frame->payload_length == 2U) {
            return HOST_PROTOCOL_OK;
        }
        if (frame->payload_length == 3U &&
            result == HOST_PROTOCOL_RESULT_OK) {
            return HOST_PROTOCOL_OK;
        }
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    case HOST_PROTOCOL_CMD_CLEAR_WATCHDOG:
    case HOST_PROTOCOL_CMD_ENABLE:
    case HOST_PROTOCOL_CMD_DISABLE:
    case HOST_PROTOCOL_CMD_MOVE_RELATIVE:
    case HOST_PROTOCOL_CMD_MOVE_ABSOLUTE:
    case HOST_PROTOCOL_CMD_SET_VELOCITY:
    case HOST_PROTOCOL_CMD_STOP:
        return frame->payload_length == 2U
                   ? HOST_PROTOCOL_OK
                   : HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    default:
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
}

static int validate_status_frame(const struct host_protocol_frame *frame)
{
    if (frame->command != HOST_PROTOCOL_CMD_GET_STATUS) {
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    if (!axis_is_single(frame->axis)) {
        return HOST_PROTOCOL_ERR_INVALID_AXIS;
    }
    return frame->payload_length == 40U
               ? HOST_PROTOCOL_OK
               : HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
}

void host_protocol_frame_init(struct host_protocol_frame *frame,
                              uint8_t type,
                              uint16_t sequence,
                              uint8_t command,
                              uint8_t axis)
{
    if (frame == NULL) {
        return;
    }

    frame->version = HOST_PROTOCOL_VERSION;
    frame->type = type;
    frame->sequence = sequence;
    frame->command = command;
    frame->axis = axis;
    frame->payload_length = 0U;
}

size_t host_protocol_frame_size(const struct host_protocol_frame *frame)
{
    if (frame == NULL || frame->payload_length > HOST_PROTOCOL_MAX_PAYLOAD) {
        return 0U;
    }
    return HOST_PROTOCOL_FIXED_OVERHEAD + frame->payload_length;
}

uint16_t host_protocol_crc16_modbus(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    size_t index;

    if (data == NULL && length != 0U) {
        return 0U;
    }

    for (index = 0U; index < length; ++index) {
        uint8_t bit;
        crc ^= data[index];
        for (bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }
    return crc;
}

int host_protocol_validate_frame(const struct host_protocol_frame *frame)
{
    if (frame == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (frame->version != HOST_PROTOCOL_VERSION) {
        return HOST_PROTOCOL_ERR_INVALID_VERSION;
    }
    if (frame->payload_length > HOST_PROTOCOL_MAX_PAYLOAD) {
        return HOST_PROTOCOL_ERR_INVALID_LENGTH;
    }

    switch (frame->type) {
    case HOST_PROTOCOL_TYPE_REQUEST:
        /*
         * 未知请求仍然是合法的协议帧：只要基础字段、长度和 CRC
         * 正确，就交给业务分发层返回 UNKNOWN_COMMAND。这样上位机
         * 可以用同一套解析路径发现固件尚未支持的命令，而不是把它
         * 误判成损坏帧。未知命令不能套用已知命令的 payload 契约，
         * 这里只检查通用轴号范围。
         */
        if (command_is_known(frame->command)) {
            return validate_request_contract(frame);
        }
        return frame->axis <= 3U ? HOST_PROTOCOL_OK
                                 : HOST_PROTOCOL_ERR_INVALID_AXIS;
    case HOST_PROTOCOL_TYPE_RESPONSE:
        /* 未知命令响应只回显 result:u16。 */
        if (!command_is_known(frame->command)) {
            if (frame->axis > 3U) {
                return HOST_PROTOCOL_ERR_INVALID_AXIS;
            }
            return frame->payload_length == 2U
                       ? HOST_PROTOCOL_OK
                       : HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        return validate_response_payload(frame);
    case HOST_PROTOCOL_TYPE_STATUS:
        /* 状态帧必须使用已定义的 GET_STATUS 命令。 */
        if (!command_is_known(frame->command)) {
            return HOST_PROTOCOL_ERR_INVALID_COMMAND;
        }
        return validate_status_frame(frame);
    default:
        return HOST_PROTOCOL_ERR_INVALID_TYPE;
    }
}

int host_protocol_encode(const struct host_protocol_frame *frame,
                         uint8_t *buffer,
                         size_t capacity,
                         size_t *encoded_length)
{
    size_t frame_length;
    uint16_t crc;
    int ret;

    if (frame == NULL || buffer == NULL || encoded_length == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    *encoded_length = 0U;

    ret = host_protocol_validate_frame(frame);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }

    frame_length = host_protocol_frame_size(frame);
    if (capacity < frame_length) {
        return HOST_PROTOCOL_ERR_BUFFER_TOO_SMALL;
    }

    buffer[0] = HOST_PROTOCOL_FRAME_HEADER_0;
    buffer[1] = HOST_PROTOCOL_FRAME_HEADER_1;
    buffer[2] = frame->version;
    buffer[3] = frame->type;
    write_u16_le(&buffer[4], frame->sequence);
    buffer[6] = frame->command;
    buffer[7] = frame->axis;
    write_u16_le(&buffer[8], frame->payload_length);
    if (frame->payload_length != 0U) {
        memcpy(&buffer[10], frame->payload, frame->payload_length);
    }

    crc = host_protocol_crc16_modbus(&buffer[2], 8U + frame->payload_length);
    write_u16_le(&buffer[10U + frame->payload_length], crc);
    *encoded_length = frame_length;
    return HOST_PROTOCOL_OK;
}

int host_protocol_decode(const uint8_t *buffer,
                         size_t length,
                         struct host_protocol_frame *frame)
{
    uint16_t payload_length;
    uint16_t expected_crc;
    uint16_t actual_crc;
    int ret;

    if (buffer == NULL || frame == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (length < HOST_PROTOCOL_MIN_FRAME_SIZE) {
        return HOST_PROTOCOL_ERR_INCOMPLETE;
    }
    if (buffer[0] != HOST_PROTOCOL_FRAME_HEADER_0 ||
        buffer[1] != HOST_PROTOCOL_FRAME_HEADER_1) {
        return HOST_PROTOCOL_ERR_INVALID_HEADER;
    }
    if (buffer[2] != HOST_PROTOCOL_VERSION) {
        return HOST_PROTOCOL_ERR_INVALID_VERSION;
    }

    payload_length = read_u16_le(&buffer[8]);
    if (payload_length > HOST_PROTOCOL_MAX_PAYLOAD) {
        return HOST_PROTOCOL_ERR_INVALID_LENGTH;
    }
    if (length != HOST_PROTOCOL_FIXED_OVERHEAD + payload_length) {
        return length < HOST_PROTOCOL_FIXED_OVERHEAD + payload_length
                   ? HOST_PROTOCOL_ERR_INCOMPLETE
                   : HOST_PROTOCOL_ERR_INVALID_LENGTH;
    }

    expected_crc = read_u16_le(&buffer[length - 2U]);
    actual_crc = host_protocol_crc16_modbus(&buffer[2], length - 4U);
    if (expected_crc != actual_crc) {
        return HOST_PROTOCOL_ERR_CRC;
    }

    frame->version = buffer[2];
    frame->type = buffer[3];
    frame->sequence = read_u16_le(&buffer[4]);
    frame->command = buffer[6];
    frame->axis = buffer[7];
    frame->payload_length = payload_length;
    if (payload_length != 0U) {
        memcpy(frame->payload, &buffer[10], payload_length);
    }

    ret = host_protocol_validate_frame(frame);
    return ret;
}

static void parser_remove_prefix(struct host_protocol_parser *parser,
                                 size_t count)
{
    if (count == 0U) {
        return;
    }
    if (count >= parser->length) {
        parser->length = 0U;
        return;
    }
    memmove(parser->buffer,
            &parser->buffer[count],
            parser->length - count);
    parser->length -= count;
}

static size_t parser_find_header(const struct host_protocol_parser *parser)
{
    size_t index;

    for (index = 0U; index < parser->length; ++index) {
        if (parser->buffer[index] == HOST_PROTOCOL_FRAME_HEADER_0) {
            return index;
        }
    }
    return parser->length;
}

static void parser_note_discard(struct host_protocol_parser *parser,
                                size_t count)
{
    parser->discarded_bytes += count;
    parser_remove_prefix(parser, count);
}

static int parser_process(struct host_protocol_parser *parser,
                          host_protocol_frame_callback callback,
                          void *context)
{
    int first_error = HOST_PROTOCOL_OK;

    for (;;) {
        size_t frame_length;
        struct host_protocol_frame frame;
        int ret;

        if (parser->length == 0U) {
            break;
        }

        if (parser->buffer[0] != HOST_PROTOCOL_FRAME_HEADER_0) {
            size_t header_index = parser_find_header(parser);
            if (header_index == parser->length) {
                /* 保留末尾的 A5，防止下一次输入补齐 A5 5A。 */
                if (parser->buffer[parser->length - 1U] ==
                    HOST_PROTOCOL_FRAME_HEADER_0) {
                    parser_note_discard(parser, parser->length - 1U);
                } else {
                    parser_note_discard(parser, parser->length);
                }
            } else {
                parser_note_discard(parser, header_index);
            }
            continue;
        }

        if (parser->length < 2U) {
            break;
        }
        if (parser->buffer[1] != HOST_PROTOCOL_FRAME_HEADER_1) {
            parser_note_discard(parser, 1U);
            continue;
        }
        if (parser->length < 10U) {
            break;
        }

        frame_length = HOST_PROTOCOL_FIXED_OVERHEAD +
                       read_u16_le(&parser->buffer[8]);
        if (frame_length > HOST_PROTOCOL_MAX_FRAME_SIZE) {
            parser->invalid_frames++;
            parser->last_error = HOST_PROTOCOL_ERR_INVALID_LENGTH;
            if (first_error == HOST_PROTOCOL_OK) {
                first_error = HOST_PROTOCOL_ERR_INVALID_LENGTH;
            }
            parser_note_discard(parser, 1U);
            continue;
        }
        if (parser->length < frame_length) {
            break;
        }

        ret = host_protocol_decode(parser->buffer, frame_length, &frame);
        if (ret != HOST_PROTOCOL_OK) {
            parser->invalid_frames++;
            parser->last_error = ret;
            if (first_error == HOST_PROTOCOL_OK) {
                first_error = ret;
            }
            /* 只丢一个字节，允许坏帧后紧邻的下一帧重新同步。 */
            parser_note_discard(parser, 1U);
            continue;
        }

        parser_remove_prefix(parser, frame_length);
        parser->decoded_frames++;
        if (callback != NULL && callback(&frame, context) != 0) {
            parser->last_error = HOST_PROTOCOL_ERR_CALLBACK;
            return HOST_PROTOCOL_ERR_CALLBACK;
        }
    }

    return first_error;
}

void host_protocol_parser_init(struct host_protocol_parser *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->last_error = HOST_PROTOCOL_OK;
}

void host_protocol_parser_reset(struct host_protocol_parser *parser)
{
    host_protocol_parser_init(parser);
}

int host_protocol_parser_feed(struct host_protocol_parser *parser,
                              const uint8_t *data,
                              size_t length,
                              host_protocol_frame_callback callback,
                              void *context)
{
    size_t index;
    int first_error = HOST_PROTOCOL_OK;

    if (parser == NULL || (data == NULL && length != 0U)) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }

    for (index = 0U; index < length; ++index) {
        int ret;

        if (parser->length >= HOST_PROTOCOL_MAX_FRAME_SIZE) {
            parser_note_discard(parser, 1U);
        }
        parser->buffer[parser->length++] = data[index];
        ret = parser_process(parser, callback, context);
        if (ret == HOST_PROTOCOL_ERR_CALLBACK) {
            return ret;
        }
        if (ret != HOST_PROTOCOL_OK && first_error == HOST_PROTOCOL_OK) {
            first_error = ret;
        }
    }

    {
        int ret = parser_process(parser, callback, context);
        if (ret == HOST_PROTOCOL_ERR_CALLBACK) {
            return ret;
        }
        if (ret != HOST_PROTOCOL_OK && first_error == HOST_PROTOCOL_OK) {
            first_error = ret;
        }
    }

    return first_error;
}

static int validate_payload_range(const uint8_t *payload,
                                  uint16_t payload_length,
                                  uint16_t offset,
                                  uint16_t width)
{
    if (payload == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (offset > payload_length || width > payload_length - offset) {
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    }
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_read_u8(const uint8_t *payload,
                                  uint16_t payload_length,
                                  uint16_t offset,
                                  uint8_t *value)
{
    int ret;

    if (value == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    ret = validate_payload_range(payload, payload_length, offset, 1U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    *value = payload[offset];
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_read_u16(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   uint16_t *value)
{
    int ret;

    if (value == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    ret = validate_payload_range(payload, payload_length, offset, 2U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    *value = read_u16_le(&payload[offset]);
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_read_u32(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   uint32_t *value)
{
    int ret;

    if (value == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    ret = validate_payload_range(payload, payload_length, offset, 4U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    *value = read_u32_le(&payload[offset]);
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_read_i32(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   int32_t *value)
{
    uint32_t raw;
    int ret;

    if (value == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    ret = host_protocol_payload_read_u32(payload, payload_length, offset, &raw);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    memcpy(value, &raw, sizeof(raw));
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_read_i64(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   int64_t *value)
{
    uint64_t raw;
    int ret;

    if (value == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    ret = validate_payload_range(payload, payload_length, offset, 8U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    raw = read_u64_le(&payload[offset]);
    memcpy(value, &raw, sizeof(raw));
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_write_u8(uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   uint8_t value)
{
    int ret = validate_payload_range(payload, payload_length, offset, 1U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    payload[offset] = value;
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_write_u16(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    uint16_t value)
{
    int ret = validate_payload_range(payload, payload_length, offset, 2U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    write_u16_le(&payload[offset], value);
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_write_u32(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    uint32_t value)
{
    int ret = validate_payload_range(payload, payload_length, offset, 4U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    write_u32_le(&payload[offset], value);
    return HOST_PROTOCOL_OK;
}

int host_protocol_payload_write_i32(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    int32_t value)
{
    uint32_t raw;

    memcpy(&raw, &value, sizeof(raw));
    return host_protocol_payload_write_u32(payload, payload_length, offset, raw);
}

int host_protocol_payload_write_i64(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    int64_t value)
{
    uint64_t raw;
    int ret;

    memcpy(&raw, &value, sizeof(raw));
    ret = validate_payload_range(payload, payload_length, offset, 8U);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    write_u64_le(&payload[offset], raw);
    return HOST_PROTOCOL_OK;
}
