/**
 * @file    motor_era_protocol.h
 * @brief   时代电机 YZ-AIM 专用功能码协议适配层。
 *
 * 本文件只供 motor_era 驱动内部使用，不向 Board 层或普通业务层公开。
 * 时代电机的 0x78、0x7B 不是标准保持寄存器操作，必须通过 modbus_bus
 * 的原始 RTU 事务发送，并由统一总线层完成 CRC、超时和互斥保护。
 */
#ifndef MOTOR_ERA_PROTOCOL_H
#define MOTOR_ERA_PROTOCOL_H

#include <stdint.h>

struct motor_era;

/* 发送 0x78 增量位置命令；响应只作为事务确认，不更新实际位置缓存。 */
int motor_era_protocol_write_relative_position(struct motor_era *motor,
                                               int32_t position);

/* 发送 0x7B 绝对位置命令；响应只作为事务确认，不更新实际位置缓存。 */
int motor_era_protocol_write_absolute_position(struct motor_era *motor,
                                               int32_t position);

/* 校验 0x78/0x7B 的完整 8 字节正常响应，不解析或更新位置缓存。 */
int motor_era_protocol_validate_position_response(uint8_t expected_function,
                                                  const uint8_t *response,
                                                  uint16_t response_length);

/*
 * 解析时代电机专用位置响应中的命令回显位置。
 * response 必须是已经由 modbus_bus 校验过 CRC 的完整 8 字节 RTU 帧。
 * 解析结果仅供诊断/测试使用，不代表 0x16/0x17 的实际位置反馈。
 */
int motor_era_protocol_parse_position_response(uint8_t expected_function,
                                               const uint8_t *response,
                                               uint16_t response_length,
                                               int32_t *position);

#endif /* MOTOR_ERA_PROTOCOL_H */