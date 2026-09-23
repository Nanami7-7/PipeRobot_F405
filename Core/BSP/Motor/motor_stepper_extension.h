/**
 * @file    motor_stepper_extension.h
 * @brief   PMC006B6 专属扩展接口。
 *
 * 公共业务只依赖 motor_base；需要访问 PMC006B6 的专属寄存器时，先通过
 * motor_stepper_get_extension() 获取受检句柄。每个函数仍以 motor_base
 * 作为对象句柄，驱动内部负责检查设备型号、控制方式、反馈类型、feature_mask 和对象锁。
 */
#ifndef MOTOR_STEPPER_EXTENSION_H
#define MOTOR_STEPPER_EXTENSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "motor_base.h"

#ifdef __cplusplus
extern "C" {
#endif

/* PMC006B6 控制器的原始状态快照，不污染公共 motor_status 的通用语义。 */
struct motor_stepper_controller_status {
    uint16_t controller_state;
    uint16_t alarm_status;
    uint16_t profile_status;
    uint16_t enable_value;
};

/* PP/PV 控制字的具名字段，避免上层直接传递难以维护的魔数。 */
struct motor_stepper_profile_control {
    bool new_setpoint;
    bool immediate;
    bool relative;
    bool halt;
    /* 0x6070 bit9：保持最终速度；仅在手册定义的模式下有意义。 */
    bool keep_final_speed;
};

/* PP/PV 状态字的具名字段。 */
struct motor_stepper_profile_status {
    uint16_t raw;
    bool target_reached;
    bool target_acknowledged;
};

/*
 * 离线程序指令。手册当前只定义一个 16 位参数字；parameter 用 int32_t
 * 承载以便显式检查范围，驱动拒绝负数或大于 UINT16_MAX 的值，不截断。
 */
struct motor_stepper_offline_instruction {
    uint16_t function;
    uint16_t options;
    int32_t parameter;
};

struct motor_stepper_system_ops {
    int (*read_node_id)(struct motor_base *base, uint8_t *node_id);
    int (*write_node_id_offline)(struct motor_base *base, uint8_t node_id);
    int (*read_group_id)(struct motor_base *base, uint8_t *group_id);
    int (*write_group_id_offline)(struct motor_base *base, uint8_t group_id);
    int (*read_baudrate)(struct motor_base *base, uint32_t *baudrate);
    int (*write_baudrate_offline)(struct motor_base *base, uint32_t baudrate);
    int (*read_node_name)(struct motor_base *base, char *buffer, size_t capacity);
    int (*read_hardware_version)(struct motor_base *base, char *buffer, size_t capacity);
    int (*read_software_version)(struct motor_base *base, char *buffer, size_t capacity);
    int (*save_object_dictionary)(struct motor_base *base);
    int (*restore_factory_settings)(struct motor_base *base);
    int (*enter_bootloader)(struct motor_base *base);
};

struct motor_stepper_basic_ops {
    int (*read_microstep)(struct motor_base *base, uint16_t *value);
    int (*write_microstep)(struct motor_base *base, uint16_t value);
    int (*read_phase_current)(struct motor_base *base, uint16_t *value);
    int (*write_phase_current)(struct motor_base *base, uint16_t value);
    int (*read_motor_position)(struct motor_base *base, int32_t *position);
    int (*write_motor_position)(struct motor_base *base, int32_t position);
    int (*read_stall_stop)(struct motor_base *base, uint8_t *enabled);
    int (*write_stall_stop)(struct motor_base *base, uint8_t enabled);
    int (*read_stall_detection)(struct motor_base *base, uint16_t *value);
    int (*write_stall_detection)(struct motor_base *base, uint16_t value);
    int (*read_current_decay)(struct motor_base *base, uint8_t *value);
    int (*write_current_decay)(struct motor_base *base, uint8_t value);
    int (*read_terminate_motion)(struct motor_base *base, uint8_t *value);
    int (*write_terminate_motion)(struct motor_base *base, uint8_t value);
};

struct motor_stepper_safety_ops {
    int (*read_external_stop_enable)(struct motor_base *base, uint16_t *value);
    int (*write_external_stop_enable)(struct motor_base *base, uint16_t value);
    int (*read_external_stop_trigger)(struct motor_base *base, uint16_t *value);
    int (*write_external_stop_trigger)(struct motor_base *base, uint16_t value);
    int (*read_debounce_ms)(struct motor_base *base, uint8_t *value);
    int (*write_debounce_ms)(struct motor_base *base, uint8_t value);
    int (*read_controller_status)(struct motor_base *base,
                                  struct motor_stepper_controller_status *status);
    int (*clear_controller_status)(struct motor_base *base, uint16_t mask);
};

struct motor_stepper_gpio_ops {
    int (*read_direction)(struct motor_base *base, uint16_t *value);
    int (*write_direction)(struct motor_base *base, uint16_t value);
    int (*read_configuration)(struct motor_base *base, uint32_t *value);
    int (*write_configuration)(struct motor_base *base, uint32_t value);
    int (*read_value)(struct motor_base *base, uint16_t *value);
    int (*write_value)(struct motor_base *base, uint16_t value);
};

struct motor_stepper_closed_loop_ops {
    int (*read_encoder_resolution)(struct motor_base *base, uint16_t *value);
    int (*write_encoder_resolution)(struct motor_base *base, uint16_t value);
    int (*read_kp)(struct motor_base *base, uint8_t *value);
    int (*write_kp)(struct motor_base *base, uint8_t value);
    int (*read_ki)(struct motor_base *base, uint8_t *value);
    int (*write_ki)(struct motor_base *base, uint8_t value);
    int (*read_kd)(struct motor_base *base, uint8_t *value);
    int (*write_kd)(struct motor_base *base, uint8_t value);
    int (*read_prefilter)(struct motor_base *base, uint8_t *value);
    int (*write_prefilter)(struct motor_base *base, uint8_t value);
    int (*read_postfilter)(struct motor_base *base, uint32_t *value);
    int (*write_postfilter)(struct motor_base *base, uint32_t value);
    int (*read_stall_length)(struct motor_base *base, uint16_t *value);
    int (*write_stall_length)(struct motor_base *base, uint16_t value);
    int (*read_torque_loop_enable)(struct motor_base *base, uint8_t *value);
    int (*write_torque_loop_enable)(struct motor_base *base, uint8_t value);
    int (*read_auto_powerdown_save)(struct motor_base *base, uint8_t *value);
    int (*write_auto_powerdown_save)(struct motor_base *base, uint8_t value);
    int (*read_encoder_position)(struct motor_base *base, int32_t *position);
    int (*read_realtime_speed)(struct motor_base *base, int32_t *speed);
};

struct motor_stepper_profile_ops {
    int (*read_acceleration)(struct motor_base *base, uint32_t *value);
    int (*write_acceleration)(struct motor_base *base, uint32_t value);
    int (*read_deceleration)(struct motor_base *base, uint32_t *value);
    int (*write_deceleration)(struct motor_base *base, uint32_t value);
    int (*read_start_speed)(struct motor_base *base, uint32_t *value);
    int (*write_start_speed)(struct motor_base *base, uint32_t value);
    int (*read_stop_speed)(struct motor_base *base, uint32_t *value);
    int (*write_stop_speed)(struct motor_base *base, uint32_t value);
    int (*read_velocity)(struct motor_base *base, int32_t *value);
    int (*write_velocity)(struct motor_base *base, int32_t value);
    int (*read_target_position)(struct motor_base *base, int32_t *value);
    int (*write_target_position)(struct motor_base *base, int32_t value);
    int (*read_control)(struct motor_base *base,
                        struct motor_stepper_profile_control *control);
    int (*write_control)(struct motor_base *base,
                         const struct motor_stepper_profile_control *control);
    int (*read_status)(struct motor_base *base,
                       struct motor_stepper_profile_status *status);
    /* PP 专用：通过 0x6070 bit4 的 0->1 边沿启动新任务。 */
    int (*start)(struct motor_base *base, bool immediate, bool relative);
    int (*halt)(struct motor_base *base);
};

struct motor_stepper_analog_ops {
    int (*read_enable)(struct motor_base *base, uint8_t *value);
    int (*write_enable)(struct motor_base *base, uint8_t value);
    int (*read_start_ad)(struct motor_base *base, uint16_t *value);
    int (*write_start_ad)(struct motor_base *base, uint16_t value);
    int (*read_interval)(struct motor_base *base, uint16_t *value);
    int (*write_interval)(struct motor_base *base, uint16_t value);
    int (*read_trigger)(struct motor_base *base, uint16_t *value);
    int (*write_trigger)(struct motor_base *base, uint16_t value);
    int (*read_min_position)(struct motor_base *base, int32_t *value);
    int (*write_min_position)(struct motor_base *base, int32_t value);
    int (*read_max_position)(struct motor_base *base, int32_t *value);
    int (*write_max_position)(struct motor_base *base, int32_t value);
    int (*read_adc)(struct motor_base *base, uint16_t *value);
};

struct motor_stepper_sync_ops {
    int (*write_speed)(struct motor_base *base, int32_t value);
    int (*write_position)(struct motor_base *base, int32_t value);
    int (*trigger)(struct motor_base *base, uint8_t group_id);
};

struct motor_stepper_limit_ops {
    int (*read_enable)(struct motor_base *base, uint16_t *value);
    int (*write_enable)(struct motor_base *base, uint16_t value);
    int (*read_upper)(struct motor_base *base, int32_t *value);
    int (*write_upper)(struct motor_base *base, int32_t value);
    int (*read_lower)(struct motor_base *base, int32_t *value);
    int (*write_lower)(struct motor_base *base, int32_t value);
};

struct motor_stepper_home_ops {
    int (*read_speed)(struct motor_base *base, uint32_t *value);
    int (*write_speed)(struct motor_base *base, uint32_t value);
    int (*read_distance)(struct motor_base *base, uint32_t *value);
    int (*write_distance)(struct motor_base *base, uint32_t value);
    /* 读取完整 0x6001 状态寄存器；手册对 bit8 的定义需实机核对。 */
    int (*read_status)(struct motor_base *base, uint16_t *value);
    /* 手册未明确独立的软件启动寄存器，当前实现保守返回 NOT_IMPLEMENTED。 */
    int (*start)(struct motor_base *base);
};

struct motor_stepper_offline_ops {
    int (*read_count)(struct motor_base *base, uint16_t *value);
    int (*write_count)(struct motor_base *base, uint16_t value);
    int (*read_pointer)(struct motor_base *base, uint16_t *value);
    int (*write_pointer)(struct motor_base *base, uint16_t value);
    int (*read_instruction)(struct motor_base *base,
                            struct motor_stepper_offline_instruction *instruction);
    int (*write_instruction)(struct motor_base *base,
                             const struct motor_stepper_offline_instruction *instruction);
    int (*save)(struct motor_base *base);
    int (*test_run)(struct motor_base *base);
    int (*read_auto_enable)(struct motor_base *base, uint8_t *value);
    int (*write_auto_enable)(struct motor_base *base, uint8_t value);
};

struct motor_stepper_extension {
    const struct motor_stepper_system_ops *system;
    const struct motor_stepper_basic_ops *basic;
    const struct motor_stepper_safety_ops *safety;
    const struct motor_stepper_gpio_ops *gpio;
    const struct motor_stepper_closed_loop_ops *closed_loop;
    const struct motor_stepper_profile_ops *profile;
    const struct motor_stepper_analog_ops *analog;
    const struct motor_stepper_sync_ops *sync;
    const struct motor_stepper_limit_ops *limit;
    const struct motor_stepper_home_ops *home;
    const struct motor_stepper_offline_ops *offline;
};

/* 只有初始化完成且确实为 PMC006B6 对象时，才返回有效扩展句柄。 */
int motor_stepper_get_extension(
    struct motor_base *base,
    const struct motor_stepper_extension **extension);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_EXTENSION_H */
