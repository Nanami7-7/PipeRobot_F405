/**
 * @file    host_dispatch.h
 * @brief   上位机电机控制命令的业务分发层。
 *
 * 本模块只负责把已经通过 host_protocol 校验的请求转换为电机公共 API
 * 调用和协议响应。它不访问 UART、DMA、Modbus 或 FreeRTOS 队列。
 */
#ifndef HOST_DISPATCH_H
#define HOST_DISPATCH_H

#include <stdbool.h>
#include <stdint.h>

#include "host_protocol.h"
#include "host_watchdog.h"
#include "motor_base.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_DISPATCH_AXIS_COUNT 3U
#define HOST_DISPATCH_BROADCAST_AXIS 0U

/* GET_DEVICE_INFO 返回的设备类型和原生单位编码。 */
enum host_dispatch_device_type {
    HOST_DISPATCH_DEVICE_PMC006B6 = 0x01,
    HOST_DISPATCH_DEVICE_YZ_AIM = 0x02
};

enum host_dispatch_position_unit {
    HOST_DISPATCH_POSITION_UNIT_PMC_NATIVE = 0x01,
    HOST_DISPATCH_POSITION_UNIT_YZ_AIM_NATIVE = 0x02
};

enum host_dispatch_velocity_unit {
    HOST_DISPATCH_VELOCITY_UNIT_PPS = 0x01,
    HOST_DISPATCH_VELOCITY_UNIT_RPM = 0x02
};

struct host_dispatch_device_info {
    uint8_t device_type;
    uint8_t position_unit;
    uint8_t velocity_unit;
};

/*
 * 业务分发上下文不拥有电机对象和看门狗对象；它只保存借用的句柄。
 * axes[0..2] 分别对应协议轴 1..3，NULL 表示该轴当前未初始化。
 */
struct host_dispatch {
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT];
    struct host_watchdog *watchdog;
    struct host_dispatch_device_info
        device_info[HOST_DISPATCH_AXIS_COUNT];
};

/* 使用项目默认的三轴设备类型和单位初始化分发上下文。 */
void host_dispatch_init(
    struct host_dispatch *dispatch,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_watchdog *watchdog);

/*
 * 处理一个已经收到的完整协议帧。
 *
 * 返回值是 host_protocol 层错误码：帧格式不合法时返回负值，调用者不应
 * 生成业务响应。合法请求的业务失败通过 response.payload[result] 返回，
 * 此时本函数仍返回 HOST_PROTOCOL_OK。
 *
 * HEARTBEAT 是单向请求，成功或失败都不会生成响应，has_response 为 false。
 */
int host_dispatch_handle(
    struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    uint32_t now_ms,
    struct host_protocol_frame *response,
    bool *has_response);

#ifdef __cplusplus
}
#endif

#endif /* HOST_DISPATCH_H */
