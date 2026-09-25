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

#define HOST_MOTOR_JOB_AXIS_COUNT 3U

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
    HOST_MOTOR_JOB_SET_MODE
};

union host_motor_job_argument {
    int64_t position;
    int32_t velocity;
    uint8_t mode;
};

struct host_motor_job {
    bool valid;
    enum host_motor_job_operation operation;
    uint16_t sequence;
    uint8_t command;
    uint8_t axis;
    union host_motor_job_argument argument;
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
    bool response_required;
    enum host_motor_job_operation operation;
    uint16_t sequence;
    uint8_t command;
    uint8_t axis;

    /* prepare 阶段已经确定的协议级结果，例如看门狗和参数错误。 */
    bool protocol_result_valid;
    uint16_t protocol_result;

    /* execute 阶段的公共电机 API 结果。 */
    int motor_result;
    struct motor_status status;
    bool status_valid;
    bool encoder_position_valid;
    int64_t encoder_position;

    uint32_t mode;
    bool mode_valid;

    /* STOP_ALL 保存每个轴的内部 motor_result，由 complete 统一映射。 */
    int stop_results[HOST_MOTOR_JOB_AXIS_COUNT];

    struct host_motor_device_info device_info[HOST_MOTOR_JOB_AXIS_COUNT];
    uint8_t device_info_count;

    /* 状态响应所需的不可变看门狗状态快照。 */
    bool watchdog_state_valid;
    bool watchdog_latched;
};

void host_motor_job_init(struct host_motor_job *job);
void host_motor_completion_init(struct host_motor_completion *completion);

motor_capability_mask_t host_motor_job_capability_for_operation(
    enum host_motor_job_operation operation);

uint16_t host_motor_job_capability_result(
    const struct motor_base *motor,
    enum host_motor_job_operation operation);

bool host_motor_job_mode_is_valid(uint32_t mode);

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

#ifdef __cplusplus
}
#endif

#endif /* HOST_MOTOR_JOB_H */
