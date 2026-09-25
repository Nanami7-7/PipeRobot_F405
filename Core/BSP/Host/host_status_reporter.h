/**
 * @file    host_status_reporter.h
 * @brief   生成 V1 type=0x82 电机状态主动上报帧的纯 C 模块。
 *
 * 本模块只组织既有协议的固定 40 字节状态 payload，并通过
 * host_protocol 编码为完整帧。不依赖 HAL、FreeRTOS、UART 或电机驱动。
 */
#ifndef HOST_STATUS_REPORTER_H
#define HOST_STATUS_REPORTER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "host_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE 40U

/* 0x82 状态 payload 中 data_valid 的位定义。 */
#define HOST_STATUS_REPORTER_DATA_VALID_POSITION \
    UINT16_C(0x0001)
#define HOST_STATUS_REPORTER_DATA_VALID_ENCODER_POSITION \
    UINT16_C(0x0002)
#define HOST_STATUS_REPORTER_DATA_VALID_VELOCITY \
    UINT16_C(0x0004)
#define HOST_STATUS_REPORTER_DATA_VALID_CURRENT \
    UINT16_C(0x0008)
#define HOST_STATUS_REPORTER_DATA_VALID_TEMPERATURE \
    UINT16_C(0x0010)
#define HOST_STATUS_REPORTER_DATA_VALID_ALARM \
    UINT16_C(0x0020)
#define HOST_STATUS_REPORTER_DATA_VALID_MASK \
    (HOST_STATUS_REPORTER_DATA_VALID_POSITION | \
     HOST_STATUS_REPORTER_DATA_VALID_ENCODER_POSITION | \
     HOST_STATUS_REPORTER_DATA_VALID_VELOCITY | \
     HOST_STATUS_REPORTER_DATA_VALID_CURRENT | \
     HOST_STATUS_REPORTER_DATA_VALID_TEMPERATURE | \
     HOST_STATUS_REPORTER_DATA_VALID_ALARM)

/* 0x82 状态 payload 中 state_valid/state_flags 的位定义。 */
#define HOST_STATUS_REPORTER_STATE_ENABLED UINT16_C(0x0001)
#define HOST_STATUS_REPORTER_STATE_RUNNING UINT16_C(0x0002)
#define HOST_STATUS_REPORTER_STATE_BUSY UINT16_C(0x0004)
#define HOST_STATUS_REPORTER_STATE_FAULT UINT16_C(0x0008)
#define HOST_STATUS_REPORTER_STATE_TARGET_REACHED UINT16_C(0x0010)
#define HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED UINT16_C(0x0020)
#define HOST_STATUS_REPORTER_STATE_MASK \
    (HOST_STATUS_REPORTER_STATE_ENABLED | \
     HOST_STATUS_REPORTER_STATE_RUNNING | \
     HOST_STATUS_REPORTER_STATE_BUSY | \
     HOST_STATUS_REPORTER_STATE_FAULT | \
     HOST_STATUS_REPORTER_STATE_TARGET_REACHED | \
     HOST_STATUS_REPORTER_STATE_WATCHDOG_LATCHED)

/*
 * 状态上报的输入快照。
 *
 * 字段直接对应 Docs/上位机设计.md 第 7.2 节的 40 字节 payload，避免
 * 在本模块中引入 motor_base.h。data_valid/state_valid 由服务层根据本次
 * 读取结果填写；相应有效位未置位时，编码器会把对应数值字段编码为 0。
 *
 * 当前 type=0x82 payload 不包含 name/unit 元数据；设备名称和单位属于
 * GET_DEVICE_INFO 的响应，不在本结构中重复定义。
 */
struct host_status_reporter_snapshot {
    uint16_t result;
    uint16_t data_valid;
    uint16_t state_valid;
    uint16_t state_flags;
    uint32_t alarm_code;
    int64_t position;
    int64_t encoder_position;
    int32_t velocity;
    int32_t current_raw;
    int32_t temperature_raw;

    /* 看门狗状态单独传入，避免服务层把 bit5 维护成第二份状态。 */
    bool watchdog_state_valid;
    bool watchdog_latched;
};

/* host_status_reporter_* 返回 host_protocol 的错误码。 */
int host_status_reporter_build_payload(
    const struct host_status_reporter_snapshot *snapshot,
    uint8_t *payload,
    size_t capacity);

int host_status_reporter_build_frame(
    uint16_t sequence,
    uint8_t axis,
    const struct host_status_reporter_snapshot *snapshot,
    struct host_protocol_frame *frame);

int host_status_reporter_encode(
    uint16_t sequence,
    uint8_t axis,
    const struct host_status_reporter_snapshot *snapshot,
    uint8_t *buffer,
    size_t capacity,
    size_t *encoded_length);

#ifdef __cplusplus
}
#endif

#endif /* HOST_STATUS_REPORTER_H */