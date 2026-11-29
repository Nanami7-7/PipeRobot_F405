/**
 * @file    host_motor_job.h
 * @brief   上位机电机命令的值语义 Job/Completion 契约。
 *
 * Job 只保存协议和业务值，不保存电机对象指针。执行阶段通过轴号从
 * 外部提供的稳定电机上下文中查找对象，避免队列中的 Job 延长或破坏
 * 电机对象生命周期。
 */
#ifndef HOST_MOTOR_JOB_H
#define HOST_MOTOR_JOB_H

#include <stdbool.h>
#include <stdint.h>

#include "host_protocol.h"
#include "motor_base.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_MOTOR_JOB_AXIS_COUNT 3U /* physical RS485 axes */
/* READ_REGISTER 一次最多读的寄存器个数（受 64 字节 payload 限制）。 */
#define HOST_MOTOR_JOB_MAX_REGISTERS 16U

/*
 * 运动互锁轴对：轴 2（转台）与轴 3（磨角）共用同一套机械行程，
 * 两者不允许同时运动。执行器在真正下发运动命令前会读取另一轴状态，
 * 只要该轴报告 BUSY/RUNNING 就返回 MOTOR_ERR_BUSY（协议结果 0x0006），
 * 由上位机等待后重试。
 */
#define HOST_MOTOR_JOB_INTERLOCK_AXIS_A 2U
#define HOST_MOTOR_JOB_INTERLOCK_AXIS_B 3U

#define HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT 4U
#include "dc_motor.h"
#include "vehicle_drive.h"

enum host_motor_job_operation {
    HOST_MOTOR_JOB_NONE = 0,
    HOST_MOTOR_JOB_DEVICE_INFO,
    HOST_MOTOR_JOB_HEARTBEAT,
    HOST_MOTOR_JOB_CLEAR_WATCHDOG,
    HOST_MOTOR_JOB_ENABLE,
    HOST_MOTOR_JOB_DISABLE,
    HOST_MOTOR_JOB_STOP,
    HOST_MOTOR_JOB_STOP_ALL,
    HOST_MOTOR_JOB_MOVE_RELATIVE,
    HOST_MOTOR_JOB_MOVE_ABSOLUTE,
    HOST_MOTOR_JOB_SET_VELOCITY,
    HOST_MOTOR_JOB_GET_STATUS,
    HOST_MOTOR_JOB_GET_MODE,
    HOST_MOTOR_JOB_SET_MODE,
    HOST_MOTOR_JOB_SET_POSITION,
    HOST_MOTOR_JOB_MOVE_RELATIVE_DEGREES,
    HOST_MOTOR_JOB_SET_ZERO,
    HOST_MOTOR_JOB_MOVE_ABSOLUTE_DEGREES,
    HOST_MOTOR_JOB_CLEAR_FAULT,
    HOST_MOTOR_JOB_READ_REGISTER,
    HOST_MOTOR_JOB_SET_DC_OUTPUT,
    HOST_MOTOR_JOB_SET_VEHICLE,
    HOST_MOTOR_JOB_STOP_VEHICLE,
    HOST_MOTOR_JOB_GET_VEHICLE_STATUS,
    HOST_MOTOR_JOB_CLEAR_VEHICLE_FAULT,
};

/*
 * Job 来源用于区分普通协议命令、内部状态采样和内部安全动作。
 * 它不描述具体设备寄存器，也不改变 operation 的业务语义。
 */
enum host_motor_job_source {
    HOST_MOTOR_JOB_SOURCE_COMMAND = 0,
    HOST_MOTOR_JOB_SOURCE_STATUS,
    HOST_MOTOR_JOB_SOURCE_INTERNAL_SAFETY
};

/*
 * 标记结果来源及其预期协议出口：普通命令响应、状态上报，或不产生帧。
 * response_required 是当前协议响应的总开关；为 false 时 response_kind
 * 应为 NONE，但 Completion 仍可被消费并用于内部诊断。具体帧编码由上层负责。
 */
enum host_motor_job_response_kind {
    HOST_MOTOR_JOB_RESPONSE_NONE = 0,
    HOST_MOTOR_JOB_RESPONSE_COMMAND,
    HOST_MOTOR_JOB_RESPONSE_STATUS
};

/*
 * Job 调度属性。它们只描述调度语义，不描述任何设备寄存器。
 *
 * REQUIRES_MOTOR 表示该操作必须由 MotorControlTask 调用 motor_*()；
 * SAFETY 表示该操作应进入安全优先路径。HEARTBEAT 不进入 Job 队列，
 * CLEAR_WATCHDOG 虽不访问电机，但仍属于安全控制路径。
 */
enum host_motor_job_operation_flags {
    HOST_MOTOR_JOB_OPERATION_NONE = 0U,
    HOST_MOTOR_JOB_OPERATION_REQUIRES_MOTOR = (1U << 0),
    HOST_MOTOR_JOB_OPERATION_SAFETY = (1U << 1)
};

/*
 * 队列中的 Job 被尚未开始的安全操作取消时使用的公开原因。
 * 这些原因不是 motor_result；对应的 Host 协议结果通过
 * host_motor_job_cancel_reason_to_protocol_result() 获取。
 */
enum host_motor_job_cancel_reason {
    HOST_MOTOR_JOB_CANCEL_NONE = 0,
    HOST_MOTOR_JOB_CANCEL_STOP_REQUESTED,
    HOST_MOTOR_JOB_CANCEL_WATCHDOG,
    HOST_MOTOR_JOB_CANCEL_QUEUE_FLUSHED
};

union host_motor_job_argument {
    int64_t position;
    int32_t velocity;
    int32_t degrees;
    struct {
        uint16_t addresses[HOST_MOTOR_JOB_MAX_REGISTERS];
        uint8_t count;
    } read_registers;
    struct {
        uint16_t duty_permille;
        uint8_t mode;
    } dc_output;
    uint8_t mode;
};

struct host_motor_job {
    bool valid;

    /* 普通 Job 默认需要协议响应；内部安全 Job 可显式关闭。 */
    bool response_required;
    enum host_motor_job_source source;
    enum host_motor_job_response_kind response_kind;

    enum host_motor_job_operation operation;
    uint16_t sequence;
    uint8_t command;
    uint8_t axis;
    union host_motor_job_argument argument;
    uint32_t received_at_ms;
    bool dc_stop_preexecuted;
    int dc_stop_result;
    bool vehicle_generation_valid;
    uint32_t vehicle_generation;
    bool safety_generation_valid;
    uint32_t safety_generation;
};

struct host_motor_device_info {
    uint8_t axis;
    uint8_t device_type;
    uint8_t position_unit;
    uint8_t velocity_unit;
};

struct host_motor_completion {
    /* 仅表示一个 valid Job 已执行并产生了可消费的结果。 */
    bool valid;

    /* execute 从 Job 复制的响应策略；无响应结果仍可被消费和诊断。 */
    bool response_required;
    enum host_motor_job_source source;
    enum host_motor_job_response_kind response_kind;

    enum host_motor_job_operation operation;
    uint16_t sequence;
    uint8_t command;
    uint8_t axis;

    /* prepare 阶段已经确定的协议级结果，例如看门狗和参数错误。 */
    bool protocol_result_valid;
    uint16_t protocol_result;

    /* execute 阶段的公共电机 API 结果。 */
    int motor_result;
    struct vehicle_drive_snapshot vehicle_status;
    bool vehicle_status_valid, vehicle_stop_valid;
    int vehicle_stop_result;
    struct dc_motor_snapshot dc_status;
    bool dc_status_valid;
    struct motor_status status;
    bool status_valid;
    bool encoder_position_valid;
    int64_t encoder_position;

    uint32_t mode;
    bool mode_valid;

    /* READ_REGISTER 批量读回的寄存器值（0xFFFF 表示该地址读失败）。 */
    uint16_t parameter_values[HOST_MOTOR_JOB_MAX_REGISTERS];
    uint8_t parameter_count;
    bool parameters_valid;

    /* STOP_ALL 保存每个轴的内部 motor_result，由 complete 统一映射。 */
    int stop_results[HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT];

    struct host_motor_device_info device_info[HOST_MOTOR_JOB_LOGICAL_AXIS_COUNT];
    uint8_t device_info_count;

    /* 状态响应所需的不可变看门狗状态快照。 */
    bool watchdog_state_valid;
    bool watchdog_latched;

    /*
     * Stage 2 值语义：目标值和实际反馈值严格分离。
     *
     * target_position 仅在绝对位置命令成功提交后有效。相对位置命令
     * 的参数仍保留在 Job->argument.position 中，它是相对位移，不伪装
     * 成绝对目标位置。
     *
     * actual_position/actual_velocity 只来自成功的状态读取，并分别受
     * MOTOR_STATUS_VALID_POSITION/VELOCITY 约束。失败事务不会置位这些
     * valid 标志，也不会暴露旧值。
     */
    bool target_position_valid;
    int64_t target_position;
    bool actual_position_valid;
    int64_t actual_position;
    bool target_velocity_valid;
    int32_t target_velocity;
    bool actual_velocity_valid;
    int32_t actual_velocity;

    /*
     * 尚未开始执行的 Job 可被安全路径取消。cancel_protocol_result 是
     * 已有 Host 协议结果码，不与 protocol_result 或 motor_result 混用。
     */
    bool cancelled;
    enum host_motor_job_cancel_reason cancel_reason;
    uint16_t cancel_protocol_result;
};

void host_motor_job_init(struct host_motor_job *job);
void host_motor_completion_init(struct host_motor_completion *completion);

motor_capability_mask_t host_motor_job_capability_for_operation(
    enum host_motor_job_operation operation);

uint16_t host_motor_job_capability_result(
    const struct motor_base *motor,
    enum host_motor_job_operation operation);

bool host_motor_job_mode_is_valid(uint32_t mode);

/* 纯函数：供后续 Worker 决定是否入电机队列和安全队列。 */
uint8_t host_motor_job_operation_flags(
    enum host_motor_job_operation operation);
bool host_motor_job_operation_requires_motor(
    enum host_motor_job_operation operation);
bool host_motor_job_operation_is_safety(
    enum host_motor_job_operation operation);

/*
 * 统一的内部错误到 Host 结果边界。该函数只转换 motor_result，不能
 * 接收或读取 protocol_result，避免两个错误层混在一起。
 */
uint16_t host_motor_job_map_motor_result(int motor_result);

/* 将公开取消原因映射到 Host 协议结果码。主动取消使用 COMMAND_CANCELLED，
 * 看门狗取消使用 WATCHDOG_LATCHED。 */
uint16_t host_motor_job_cancel_reason_to_protocol_result(
    enum host_motor_job_cancel_reason reason);

/*
 * 标记一个已经建立 Completion 元数据、但尚未开始电机事务的 Job 被取消。
 * 函数不会把取消伪装成 motor 成功；调用者必须先将 completion.valid 置为
 * true 并填入 operation/sequence/command/axis。
 */
void host_motor_completion_mark_cancelled(
    struct host_motor_completion *completion,
    enum host_motor_job_cancel_reason reason);

/*
 * 执行一个已经由 host_dispatch_prepare 校验过的 Job。
 *
 * axes[0..2] 是执行上下文持有的借用句柄；Job 本身不拥有这些对象。
 * execute 会再次校验 Job 的 operation/command/axis、能力和参数，防止
 * 队列边界上的数据损坏或对象状态变化绕过安全检查。
 *
 * Completion 由本函数完整填充；调用者如需补充看门狗等跨层快照，应在
 * execute 返回后写入 completion，再交给 host_dispatch_complete()。如果 Job
 * 为 NULL 或 valid=false，本函数只重置 completion，completion->valid 保持
 * false，不产生可供 Complete 阶段消费的业务结果。
 */
int host_motor_job_execute(
    const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
    struct host_motor_completion *completion);

int host_motor_job_execute_with_controls(
    const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
    struct dc_motor *dc, struct vehicle_drive *vehicle, uint32_t now_ms,
    struct host_motor_completion *completion);

int host_motor_job_execute_with_dc(
    const struct host_motor_job *job,
    struct motor_base *const axes[HOST_MOTOR_JOB_AXIS_COUNT],
    struct dc_motor *dc, struct host_motor_completion *completion);

#ifdef __cplusplus
}
#endif

#endif /* HOST_MOTOR_JOB_H */
