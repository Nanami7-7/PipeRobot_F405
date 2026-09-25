/**
 * @file    host_protocol.h
 * @brief   上位机电机控制协议的纯 C 编解码与增量解析模块。
 *
 * 本模块只处理 USART1 上的协议帧：帧头、字段、payload、CRC-16/MODBUS
 * 以及字节流重组。它不依赖 HAL、FreeRTOS、UART 或电机驱动，因此可以
 * 在 MCU、Host C 测试和上位机工具中复用。
 */
#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_PROTOCOL_VERSION             0x01U
#define HOST_PROTOCOL_MAX_PAYLOAD         64U
#define HOST_PROTOCOL_HEADER_SIZE         2U
#define HOST_PROTOCOL_FIXED_OVERHEAD      12U
#define HOST_PROTOCOL_MIN_FRAME_SIZE      HOST_PROTOCOL_FIXED_OVERHEAD
#define HOST_PROTOCOL_MAX_FRAME_SIZE      \
    (HOST_PROTOCOL_FIXED_OVERHEAD + HOST_PROTOCOL_MAX_PAYLOAD)

/* 帧类型。HEARTBEAT 只允许作为请求，不产生普通响应帧。 */
enum host_protocol_frame_type {
    HOST_PROTOCOL_TYPE_REQUEST = 0x01,
    HOST_PROTOCOL_TYPE_RESPONSE = 0x81,
    HOST_PROTOCOL_TYPE_STATUS = 0x82
};

/* V1 电机控制命令。 */
enum host_protocol_command {
    HOST_PROTOCOL_CMD_GET_DEVICE_INFO = 0x01,
    HOST_PROTOCOL_CMD_HEARTBEAT = 0x02,
    HOST_PROTOCOL_CMD_CLEAR_WATCHDOG = 0x03,
    HOST_PROTOCOL_CMD_ENABLE = 0x10,
    HOST_PROTOCOL_CMD_DISABLE = 0x11,
    HOST_PROTOCOL_CMD_MOVE_RELATIVE = 0x20,
    HOST_PROTOCOL_CMD_MOVE_ABSOLUTE = 0x21,
    HOST_PROTOCOL_CMD_SET_VELOCITY = 0x22,
    HOST_PROTOCOL_CMD_STOP = 0x30,
    HOST_PROTOCOL_CMD_STOP_ALL = 0x31,
    HOST_PROTOCOL_CMD_GET_STATUS = 0x40,
    HOST_PROTOCOL_CMD_GET_MODE = 0x50,
    HOST_PROTOCOL_CMD_SET_MODE = 0x51
};

/* PMC006B6 工作模式值；该枚举不限制 SET_MODE 的线上的 u8 字段。 */
enum host_protocol_motor_mode {
    HOST_PROTOCOL_MODE_POSITION = 0x00,
    HOST_PROTOCOL_MODE_VELOCITY = 0x01,
    HOST_PROTOCOL_MODE_PP = 0x04,
    HOST_PROTOCOL_MODE_PV = 0x05
};

/* 协议响应中的结果码。 */
enum host_protocol_result_code {
    HOST_PROTOCOL_RESULT_OK = 0x0000,
    HOST_PROTOCOL_RESULT_INVALID_PARAMETER = 0x0001,
    HOST_PROTOCOL_RESULT_UNKNOWN_COMMAND = 0x0003,
    HOST_PROTOCOL_RESULT_INVALID_AXIS = 0x0004,
    HOST_PROTOCOL_RESULT_INVALID_LENGTH = 0x0005,
    HOST_PROTOCOL_RESULT_BUSY = 0x0006,
    HOST_PROTOCOL_RESULT_NOT_SUPPORTED = 0x0007,
    HOST_PROTOCOL_RESULT_RANGE = 0x0008,
    HOST_PROTOCOL_RESULT_TIMEOUT = 0x0009,
    HOST_PROTOCOL_RESULT_COMMUNICATION = 0x000A,
    HOST_PROTOCOL_RESULT_PROTOCOL = 0x000B,
    HOST_PROTOCOL_RESULT_DEVICE_REJECTED = 0x000C,
    HOST_PROTOCOL_RESULT_MULTI_AXIS_NOT_ALL_OK = 0x000D,
    HOST_PROTOCOL_RESULT_NOT_INITIALIZED = 0x000E,
    HOST_PROTOCOL_RESULT_FAULT = 0x000F,
    HOST_PROTOCOL_RESULT_WATCHDOG_NOT_READY = 0x0010,
    HOST_PROTOCOL_RESULT_WATCHDOG_LATCHED = 0x0011,
    HOST_PROTOCOL_RESULT_COMMAND_CANCELLED = 0x0012
};

/* 编解码和解析返回值；成功为 0，失败为负值。 */
enum host_protocol_error {
    HOST_PROTOCOL_OK = 0,
    HOST_PROTOCOL_ERR_INVALID_ARGUMENT = -1,
    HOST_PROTOCOL_ERR_BUFFER_TOO_SMALL = -2,
    HOST_PROTOCOL_ERR_INVALID_HEADER = -3,
    HOST_PROTOCOL_ERR_INVALID_VERSION = -4,
    HOST_PROTOCOL_ERR_INVALID_TYPE = -5,
    HOST_PROTOCOL_ERR_INVALID_COMMAND = -6,
    HOST_PROTOCOL_ERR_INVALID_AXIS = -7,
    HOST_PROTOCOL_ERR_INVALID_LENGTH = -8,
    HOST_PROTOCOL_ERR_INVALID_PAYLOAD = -9,
    HOST_PROTOCOL_ERR_CRC = -10,
    HOST_PROTOCOL_ERR_INCOMPLETE = -11,
    HOST_PROTOCOL_ERR_CALLBACK = -12
};

/* 不含帧头和 CRC 的协议字段；payload 始终由结构体自身拥有。 */
struct host_protocol_frame {
    uint8_t version;
    uint8_t type;
    uint16_t sequence;
    uint8_t command;
    uint8_t axis;
    uint16_t payload_length;
    uint8_t payload[HOST_PROTOCOL_MAX_PAYLOAD];
};

/* 收到一个完整且校验通过的帧时调用；返回非零会终止本次 feed。 */
typedef int (*host_protocol_frame_callback)(
    const struct host_protocol_frame *frame,
    void *context);

/*
 * 增量解析器不申请动态内存。它最多缓存一帧完整数据，能够处理半帧、
 * 粘包、多帧、帧头前噪声以及 CRC/长度错误后的重新同步。
 */
struct host_protocol_parser {
    uint8_t buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t length;
    size_t decoded_frames;
    size_t invalid_frames;
    size_t discarded_bytes;
    int last_error;
};

/* 初始化一个协议帧，payload_length 被置为 0。 */
void host_protocol_frame_init(struct host_protocol_frame *frame,
                              uint8_t type,
                              uint16_t sequence,
                              uint8_t command,
                              uint8_t axis);

/* 返回编码后的完整帧长度；参数无效或 payload 超限时返回 0。 */
size_t host_protocol_frame_size(const struct host_protocol_frame *frame);

/* 计算 CRC-16/MODBUS；CRC 的两个线上字节按小端序发送。 */
uint16_t host_protocol_crc16_modbus(const uint8_t *data, size_t length);

/* 校验结构体中的协议字段和命令 payload 形状。 */
int host_protocol_validate_frame(const struct host_protocol_frame *frame);

/* 将结构体编码为完整帧，返回 0 表示成功。 */
int host_protocol_encode(const struct host_protocol_frame *frame,
                         uint8_t *buffer,
                         size_t capacity,
                         size_t *encoded_length);

/* 校验并解码一帧完整字节数据；length 必须与 payload_length 完全一致。 */
int host_protocol_decode(const uint8_t *buffer,
                         size_t length,
                         struct host_protocol_frame *frame);

/* 解析器生命周期和字节流入口。 */
void host_protocol_parser_init(struct host_protocol_parser *parser);
void host_protocol_parser_reset(struct host_protocol_parser *parser);

/*
 * 向解析器输入任意长度的字节流。
 *
 * 返回 HOST_PROTOCOL_OK 表示本次输入没有发现完整的坏帧；如果发现坏帧，
 * 函数会丢弃坏帧并继续寻找后续帧，同时返回本次遇到的第一个错误码。
 * 已经成功解析的帧仍会通过 callback 交付。半帧只会保留，不视为错误。
 */
int host_protocol_parser_feed(struct host_protocol_parser *parser,
                              const uint8_t *data,
                              size_t length,
                              host_protocol_frame_callback callback,
                              void *context);

/* 通用 payload 小端字段访问函数，避免上层重复编写移位和边界检查。 */
int host_protocol_payload_read_u8(const uint8_t *payload,
                                  uint16_t payload_length,
                                  uint16_t offset,
                                  uint8_t *value);
int host_protocol_payload_read_u16(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   uint16_t *value);
int host_protocol_payload_read_u32(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   uint32_t *value);
int host_protocol_payload_read_i32(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   int32_t *value);
int host_protocol_payload_read_i64(const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   int64_t *value);

int host_protocol_payload_write_u8(uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t offset,
                                   uint8_t value);
int host_protocol_payload_write_u16(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    uint16_t value);
int host_protocol_payload_write_u32(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    uint32_t value);
int host_protocol_payload_write_i32(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    int32_t value);
int host_protocol_payload_write_i64(uint8_t *payload,
                                    uint16_t payload_length,
                                    uint16_t offset,
                                    int64_t value);

#ifdef __cplusplus
}
#endif

#endif /* HOST_PROTOCOL_H */
