/**
 * @file    motor_stepper.h
 * @brief   PMC006B6 步进电机驱动对象声明。
 *
 * 驱动保存共享 Modbus 总线、控制方式、反馈类型和少量已确认的缓存值。
 * 寄存器映射及通信细节隐藏在 motor_stepper.c 中，业务层不应直接访问寄存器。
 */
#ifndef MOTOR_STEPPER_H
#define MOTOR_STEPPER_H

#include <stdint.h>

#include "motor_base.h"
#include "motor_modbus.h"
#include "motor_stepper_extension.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 电机的控制方式：开环控制不会使用反馈量参与位置闭环调节。 */
enum motor_stepper_control_mode {
    MOTOR_STEPPER_CONTROL_OPEN_LOOP = 0,
    MOTOR_STEPPER_CONTROL_CLOSED_LOOP
};

/* 编码器/位置反馈类型；不能由绝对位置运动命令推断。 */
enum motor_stepper_feedback_type {
    MOTOR_STEPPER_FEEDBACK_NONE = 0,
    MOTOR_STEPPER_FEEDBACK_INCREMENTAL,
    MOTOR_STEPPER_FEEDBACK_ABSOLUTE_SINGLE_TURN,
    MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN
};

/* 手册定义的工作模式，值直接对应 0x6007。 */
enum motor_stepper_mode {
    MOTOR_STEPPER_MODE_POSITION = 0,
    MOTOR_STEPPER_MODE_SPEED = 1,
    MOTOR_STEPPER_MODE_PP = 4,
    MOTOR_STEPPER_MODE_PV = 5
};

/*
 * 工作模式允许掩码：每一位对应一个 0x6007 工作模式值。
 * 该掩码只描述“本实例允许切换到哪些控制模式”，不描述控制方式
 * （开环/闭环）或反馈器类型；三者必须保持独立配置。
 */
#define MOTOR_STEPPER_MODE_MASK_POSITION \
    (UINT32_C(1) << MOTOR_STEPPER_MODE_POSITION)
#define MOTOR_STEPPER_MODE_MASK_SPEED \
    (UINT32_C(1) << MOTOR_STEPPER_MODE_SPEED)
#define MOTOR_STEPPER_MODE_MASK_PP \
    (UINT32_C(1) << MOTOR_STEPPER_MODE_PP)
#define MOTOR_STEPPER_MODE_MASK_PV \
    (UINT32_C(1) << MOTOR_STEPPER_MODE_PV)
#define MOTOR_STEPPER_MODE_MASK_ALL \
    (MOTOR_STEPPER_MODE_MASK_POSITION | MOTOR_STEPPER_MODE_MASK_SPEED | \
     MOTOR_STEPPER_MODE_MASK_PP | MOTOR_STEPPER_MODE_MASK_PV)

/*
 * PMC006B6 专属扩展组开关。
 * 具体接口由 motor_stepper_extension.h 提供；关闭某组后不得发送对应帧。
 */
typedef uint32_t motor_stepper_feature_mask_t;
#define MOTOR_STEPPER_FEATURE_SYSTEM       (UINT32_C(1) << 0)
#define MOTOR_STEPPER_FEATURE_BASIC        (UINT32_C(1) << 1)
#define MOTOR_STEPPER_FEATURE_SAFETY       (UINT32_C(1) << 2)
#define MOTOR_STEPPER_FEATURE_GPIO         (UINT32_C(1) << 3)
#define MOTOR_STEPPER_FEATURE_CLOSED_LOOP  (UINT32_C(1) << 4)
#define MOTOR_STEPPER_FEATURE_PROFILE      (UINT32_C(1) << 5)
#define MOTOR_STEPPER_FEATURE_ANALOG       (UINT32_C(1) << 6)
#define MOTOR_STEPPER_FEATURE_SYNC         (UINT32_C(1) << 7)
#define MOTOR_STEPPER_FEATURE_LIMIT        (UINT32_C(1) << 8)
#define MOTOR_STEPPER_FEATURE_HOME         (UINT32_C(1) << 9)
#define MOTOR_STEPPER_FEATURE_OFFLINE      (UINT32_C(1) << 10)

#define MOTOR_STEPPER_FEATURE_ALL \
    (MOTOR_STEPPER_FEATURE_SYSTEM | MOTOR_STEPPER_FEATURE_BASIC | \
     MOTOR_STEPPER_FEATURE_SAFETY | MOTOR_STEPPER_FEATURE_GPIO | \
     MOTOR_STEPPER_FEATURE_CLOSED_LOOP | MOTOR_STEPPER_FEATURE_PROFILE | \
     MOTOR_STEPPER_FEATURE_ANALOG | MOTOR_STEPPER_FEATURE_SYNC | \
     MOTOR_STEPPER_FEATURE_LIMIT | MOTOR_STEPPER_FEATURE_HOME | \
     MOTOR_STEPPER_FEATURE_OFFLINE)

/*
 * 每个 PMC006B6 实例的控制方式、反馈器类型、默认工作模式和扩展配置。
 * control_mode 描述驱动控制策略；feedback_type 描述实物反馈器类型，二者不能互相推断。
 * default_mode 描述启动时希望使用的工作模式，但初始化阶段只读取真实 0x6007，
 * 不会因为设备当前模式与该期望值不一致而失败，也不会自动写入设备。
 * allowed_mode_mask 限制运行期间允许通过 SET_MODE 切换到的工作模式。
 * 为兼容旧调用者，allowed_mode_mask 为 0 时按全部已知模式处理。
 * 开环模式即使配置了反馈器类型，也不会公开编码器位置或闭环实时速度接口。
 */
/* 14 位绝对值编码器装在电机轴：16384 计数/电机圈。 */
#define MOTOR_STEPPER_ENCODER_COUNTS_PER_REV 16384

struct motor_stepper_config {
    enum motor_stepper_control_mode control_mode;
    enum motor_stepper_feedback_type feedback_type;
    enum motor_stepper_mode default_mode;
    uint32_t allowed_mode_mask;
    motor_stepper_feature_mask_t feature_mask;
    /* 电机圈数 : 输出圈数（减速比）；用于把输出角度换算成电机计数。1/1=直连。 */
    uint16_t reduction_num;
    uint16_t reduction_den;
    /* 位置软限位（电机位置计数）；min==max==0 表示不限位。 */
    int32_t limit_min;
    int32_t limit_max;
};

/* 控制器状态缓存有效位，供 PMC006B6 专属扩展接口使用。 */
#define MOTOR_STEPPER_CACHE_VALID_CONTROLLER_STATE (UINT32_C(1) << 0)
#define MOTOR_STEPPER_CACHE_VALID_ALARM_STATUS     (UINT32_C(1) << 1)
#define MOTOR_STEPPER_CACHE_VALID_PROFILE_STATUS   (UINT32_C(1) << 2)
#define MOTOR_STEPPER_CACHE_VALID_ENABLE_VALUE     (UINT32_C(1) << 3)

/* PMC006B6 的具体对象：公共基类必须放在首成员，便于 container_of 转换。 */
struct motor_stepper {
    struct motor_base base;
    struct motor_modbus_endpoint endpoint;
    struct motor_stepper_config config;

    /* 最近一次确认成功的速度缓存，单位为 PMC006B6 原生 pps。 */
    int32_t cached_velocity;
    /* 最近一次确认成功的位置缓存，单位为控制器原生位置计数。 */
    int64_t cached_position;
    /* 最近一次确认成功的工作模式。 */
    uint32_t cached_mode;
    /* 位置、速度和模式缓存的有效性位。 */
    uint32_t cache_valid_fields;

    /* 零位标定（方案 A 软件偏置）：机械零点对应的电机位置计数。 */
    int32_t zero_position;
    uint8_t zero_valid;

    /* 最近一次完整状态读取得到的 PMC006B6 原始状态字。 */
    uint16_t cached_controller_state;
    uint16_t cached_alarm_status;
    uint16_t cached_profile_status;
    uint16_t cached_enable_value;
    uint32_t controller_cache_valid_fields;

    /* 根据 feature_mask 和硬件类型裁剪后的受检扩展句柄。 */
    struct motor_stepper_extension extension;
};

int motor_stepper_init(struct motor_stepper *motor, const char *name,
                       const struct motor_modbus_endpoint *endpoint,
                       const struct motor_stepper_config *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_H */
