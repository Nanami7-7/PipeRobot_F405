/**
 * @file    host_dispatch.h
 * @brief   上位机电机控制命令的准备、执行编排与响应完成层。
 *
 * 本模块只负责协议帧、公共电机语义和 Job/Completion 之间的转换；不访问
 * UART、DMA、Modbus 或 FreeRTOS 队列。实际电机 API 调用统一由
 * host_motor_job 执行器完成。
 */
#ifndef HOST_DISPATCH_H
#define HOST_DISPATCH_H

#include <stdbool.h>
#include <stdint.h>

#include "host_motor_job.h"
#include "host_protocol.h"
#include "host_watchdog.h"
#include "motor_base.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_DISPATCH_AXIS_COUNT 3U /* physical RS485 handles */
#define HOST_DISPATCH_LOGICAL_AXIS_COUNT 4U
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
    struct dc_motor *dc;
    struct vehicle_drive *vehicle;
    struct host_dispatch_device_info
        device_info[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
};

/* 使用项目默认的三轴设备类型和单位初始化分发上下文。 */
void host_dispatch_init(
    struct host_dispatch *dispatch,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_watchdog *watchdog);

/*
 * 只做协议、轴、看门狗、参数和能力校验，并生成结构化 Job 或即时
 * Completion。成功返回 HOST_PROTOCOL_OK；业务拒绝不会通过返回负值表达，
 * 而是写入 completion->protocol_result。
 */
int host_dispatch_prepare(
    struct host_dispatch *dispatch,
    const struct host_protocol_frame *request,
    uint32_t now_ms,
    struct host_motor_job *job,
    struct host_motor_completion *completion,
    bool *needs_execution);

/*
 * 将已经完成的 Job/Completion 转换为协议响应。HEARTBEAT 等无响应操作会
 * 将 has_response 置为 false。该函数不访问电机、看门狗或分发上下文。
 */
int host_dispatch_complete(
    const struct host_motor_completion *completion,
    struct host_protocol_frame *response,
    bool *has_response);

/*
 * 兼容现有同步调用者：prepare -> host_motor_job_execute -> complete。
 * 后续 MotorControlTask 接入后，worker 应直接调用 prepare/execute/complete，
 * 不再使用此过渡接口。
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
