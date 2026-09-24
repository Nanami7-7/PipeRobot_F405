/**
 * @file    motor_era_protocol.c
 * @brief   时代电机 YZ-AIM 0x78/0x7B 专用位置协议实现。
 *
 * 协议帧中的请求位置按普通 32 位大端顺序发送；设备响应的四个位置字节
 * 则按手册给出的特殊顺序返回。CRC、串口收发、响应超时和总线锁均由
 * modbus_bus 与 libmodbus 负责，本文件不直接访问 UART 或计算 CRC。
 */
#include "motor_era_protocol.h"

#include "modbus_bus.h"
#include "motor_era.h"

/* 手册第二张图标题疑似误写为 0x78，表格功能码明确为 0x7B；实现以表格为准。 */
#define MOTOR_ERA_FUNC_RELATIVE              ((uint8_t)0x78U)
#define MOTOR_ERA_FUNC_ABSOLUTE              ((uint8_t)0x7BU)
#define MOTOR_ERA_POSITION_FRAME_LENGTH     ((uint16_t)8U)

/* 将总线层错误转换为统一的电机驱动错误。 */
static int motor_era_protocol_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_OK) return MOTOR_OK;
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_BUSY) return MOTOR_ERR_BUSY;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    if (ret == MODBUS_BUS_ERR_PROTOCOL) return MOTOR_ERR_PROTOCOL;
    if (ret == MODBUS_BUS_ERR_DEVICE) return MOTOR_ERR_DEVICE;
    return MOTOR_ERR_IO;
}

/* 将有符号位置按设备要求编码为四个连续的大端字节。 */
static void motor_era_protocol_encode_position(int32_t position,
                                               uint8_t payload[4])
{
    uint32_t raw = (uint32_t)position;

    payload[0] = (uint8_t)(raw >> 24);
    payload[1] = (uint8_t)(raw >> 16);
    payload[2] = (uint8_t)(raw >> 8);
    payload[3] = (uint8_t)raw;
}

int motor_era_protocol_validate_position_response(uint8_t expected_function,
                                                   const uint8_t *response,
                                                   uint16_t response_length)
{
    if (response == NULL ||
        response_length != MOTOR_ERA_POSITION_FRAME_LENGTH ||
        (expected_function != MOTOR_ERA_FUNC_RELATIVE &&
         expected_function != MOTOR_ERA_FUNC_ABSOLUTE) ||
        response[1] != expected_function) {
        return MOTOR_ERR_PROTOCOL;
    }
    return MOTOR_OK;
}

int motor_era_protocol_parse_position_response(uint8_t expected_function,
                                               const uint8_t *response,
                                               uint16_t response_length,
                                               int32_t *position)
{
    uint32_t raw_position;

    if (position == NULL ||
        motor_era_protocol_validate_position_response(expected_function,
                                                      response,
                                                      response_length) != MOTOR_OK) {
        return MOTOR_ERR_PROTOCOL;
    }

    /*
     * 时代电机响应的字节顺序不是普通 32 位大端顺序：
     * response[2] 为 PU8~15，response[3] 为 PU0~7，
     * response[4] 为 PU24~31，response[5] 为 PU16~23。
     */
    raw_position = ((uint32_t)response[4] << 24) |
                   ((uint32_t)response[5] << 16) |
                   ((uint32_t)response[2] << 8) |
                   (uint32_t)response[3];
    *position = (int32_t)raw_position;
    return MOTOR_OK;
}

/* 发送一个 0x78/0x7B 位置事务；响应只用于确认事务，不覆盖位置反馈缓存。 */
static int motor_era_protocol_write_position(struct motor_era *motor,
                                             uint8_t function,
                                             int32_t position)
{
    uint8_t payload[4];
    uint8_t response[MOTOR_ERA_POSITION_FRAME_LENGTH];
    struct modbus_raw_request request = {0};
    int ret;

    if (motor == NULL || motor->endpoint.bus == NULL ||
        (function != MOTOR_ERA_FUNC_RELATIVE &&
         function != MOTOR_ERA_FUNC_ABSOLUTE)) {
        return MOTOR_ERR_INVALID;
    }

    motor_era_protocol_encode_position(position, payload);
    request.slave_id = motor->endpoint.slave_id;
    request.function_code = function;
    request.request_data = payload;
    request.request_length = (uint16_t)sizeof(payload);
    request.response_data = response;
    request.response_capacity = (uint16_t)sizeof(response);
    request.expected_response_length = MOTOR_ERA_POSITION_FRAME_LENGTH;

    ret = motor_era_protocol_map_bus_error(
        modbus_bus_raw_transaction(motor->endpoint.bus, &request));
    if (ret != MOTOR_OK) {
        return ret;
    }

    /*
     * 响应中的位置字节是设备对本次命令的协议回显，只确认事务格式和
     * 功能码；实际位置必须通过标准寄存器 0x16/0x17 另行读取。
     */
    return motor_era_protocol_validate_position_response(
        function, response, request.response_length);
}

int motor_era_protocol_write_relative_position(struct motor_era *motor,
                                               int32_t position)
{
    return motor_era_protocol_write_position(motor, MOTOR_ERA_FUNC_RELATIVE,
                                             position);
}

int motor_era_protocol_write_absolute_position(struct motor_era *motor,
                                               int32_t position)
{
    return motor_era_protocol_write_position(motor, MOTOR_ERA_FUNC_ABSOLUTE,
                                             position);
}