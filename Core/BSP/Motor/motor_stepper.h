/**
 * @file    motor_stepper.h
 * @brief   PMC006B6 步进电机驱动对象声明。
 *
 * 驱动保存共享 Modbus 总线、设备硬件类型和少量已确认的缓存值。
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

/* PMC006B6 的硬件反馈类型。Board 层必须为每个实例明确配置。 */
enum motor_stepper_hardware_type {
    MOTOR_STEPPER_OPEN_LOOP = 0,
    MOTOR_STEPPER_INCREMENTAL_CLOSED_LOOP,
    MOTOR_STEPPER_ABSOLUTE_CLOSED_LOOP
};

/* 手册定义的工作模式，值直接对应 0x6007。 */
enum motor_stepper_mode {
    MOTOR_STEPPER_MODE_POSITION = 0,
    MOTOR_STEPPER_MODE_SPEED = 1,
    MOTOR_STEPPER_MODE_PP = 4,
    MOTOR_STEPPER_MODE_PV = 5
};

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

/* 每个 PMC006B6 实例的硬件和扩展配置。 */
struct motor_stepper_config {
    enum motor_stepper_hardware_type hardware_type;
    motor_stepper_feature_mask_t feature_mask;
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
