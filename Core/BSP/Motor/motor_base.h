/**
 * @file    motor_base.h
 * @brief   电机公共基类、分组操作接口和统一错误语义。
 *
 * 上层只通过本文件提供的包装函数表达生命周期、运动、反馈和配置意图。
 * 具体电机驱动负责把这些意图转换为设备寄存器或专用 Modbus 事务。
 */
#ifndef MOTOR_BASE_H
#define MOTOR_BASE_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

struct motor_base;

/* 电机对象锁的最长等待时间，避免调用者永久阻塞。 */
#ifndef MOTOR_OBJECT_LOCK_TIMEOUT_MS
#define MOTOR_OBJECT_LOCK_TIMEOUT_MS 100U
#endif

/* 能力位使用固定宽度类型，避免受编译器 int/long 宽度影响。 */
typedef uint32_t motor_capability_mask_t;

/*
 * 公共能力位：只描述上层可以安全调用的能力。
 *
 * 这些数值一旦发布就不再随意调整。bit 19 曾被临时用于“自定义功能”，
 * 现在有意保留为空位：时代电机的 0x78/0x7B 只是运动能力的内部协议，
 * 不应伪装成一个没有公共回调的通用能力。
 */
#define MOTOR_CAP_ENABLE               (UINT32_C(1) << 0)
#define MOTOR_CAP_DISABLE              (UINT32_C(1) << 1)
#define MOTOR_CAP_STOP                 (UINT32_C(1) << 2)
#define MOTOR_CAP_QUICK_STOP           (UINT32_C(1) << 3)
#define MOTOR_CAP_MOVE_RELATIVE        (UINT32_C(1) << 4)
#define MOTOR_CAP_MOVE_ABSOLUTE        (UINT32_C(1) << 5)
#define MOTOR_CAP_SET_VELOCITY         (UINT32_C(1) << 6)
#define MOTOR_CAP_GET_VELOCITY         (UINT32_C(1) << 7)
#define MOTOR_CAP_GET_POSITION         (UINT32_C(1) << 8)
#define MOTOR_CAP_GET_ENCODER_POSITION (UINT32_C(1) << 9)
#define MOTOR_CAP_SET_ACCELERATION     (UINT32_C(1) << 10)
#define MOTOR_CAP_SET_DECELERATION     (UINT32_C(1) << 11)
#define MOTOR_CAP_HOME                 (UINT32_C(1) << 12)
#define MOTOR_CAP_GET_ALARM            (UINT32_C(1) << 13)
#define MOTOR_CAP_GET_CURRENT          (UINT32_C(1) << 14)
#define MOTOR_CAP_GET_TEMPERATURE      (UINT32_C(1) << 15)
#define MOTOR_CAP_SET_MODE             (UINT32_C(1) << 16)
#define MOTOR_CAP_GET_MODE             (UINT32_C(1) << 17)
#define MOTOR_CAP_SAVE_PARAMETERS      (UINT32_C(1) << 18)
#define MOTOR_CAP_SET_POSITION          (UINT32_C(1) << 19)
#define MOTOR_CAP_MOVE_RELATIVE_DEGREES  (UINT32_C(1) << 25)
#define MOTOR_CAP_SET_ZERO                (UINT32_C(1) << 26)
#define MOTOR_CAP_MOVE_ABSOLUTE_DEGREES   (UINT32_C(1) << 27)
#define MOTOR_CAP_RESET                (UINT32_C(1) << 20)
#define MOTOR_CAP_CLEAR_FAULT          (UINT32_C(1) << 21)
#define MOTOR_CAP_GET_STATUS           (UINT32_C(1) << 22)
#define MOTOR_CAP_READ_PARAMETER       (UINT32_C(1) << 23)
#define MOTOR_CAP_WRITE_PARAMETER      (UINT32_C(1) << 24)

/* 按 ops 分组的合法能力集合，用于初始化阶段自动校验能力和回调的一致性。 */
#define MOTOR_CAP_CONTROL_MASK \
    (MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE | MOTOR_CAP_STOP | \
     MOTOR_CAP_QUICK_STOP | MOTOR_CAP_RESET | MOTOR_CAP_CLEAR_FAULT)

#define MOTOR_CAP_MOTION_MASK \
    (MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE | \
     MOTOR_CAP_MOVE_RELATIVE_DEGREES | MOTOR_CAP_MOVE_ABSOLUTE_DEGREES | \
     MOTOR_CAP_SET_VELOCITY | MOTOR_CAP_SET_ACCELERATION | \
     MOTOR_CAP_SET_DECELERATION | MOTOR_CAP_HOME)

#define MOTOR_CAP_FEEDBACK_MASK \
    (MOTOR_CAP_GET_VELOCITY | MOTOR_CAP_GET_POSITION | \
     MOTOR_CAP_GET_ENCODER_POSITION | MOTOR_CAP_GET_ALARM | \
     MOTOR_CAP_GET_CURRENT | MOTOR_CAP_GET_TEMPERATURE | \
     MOTOR_CAP_GET_STATUS)

#define MOTOR_CAP_CONFIG_MASK \
    (MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE | MOTOR_CAP_SET_POSITION | \
     MOTOR_CAP_SET_ZERO | MOTOR_CAP_SAVE_PARAMETERS | \
     MOTOR_CAP_READ_PARAMETER | MOTOR_CAP_WRITE_PARAMETER)

#define MOTOR_CAP_ALL \
    (MOTOR_CAP_CONTROL_MASK | MOTOR_CAP_MOTION_MASK | \
     MOTOR_CAP_FEEDBACK_MASK | MOTOR_CAP_CONFIG_MASK)

/* 反馈字段有效性标志：只有对应数据确实读取成功时才能置位。 */
#define MOTOR_STATUS_VALID_POSITION    (1UL << 0)
#define MOTOR_STATUS_VALID_VELOCITY    (1UL << 1)
#define MOTOR_STATUS_VALID_CURRENT     (1UL << 2)
#define MOTOR_STATUS_VALID_TEMPERATURE (1UL << 3)
#define MOTOR_STATUS_VALID_ALARM       (1UL << 4)

/* 设备状态标志：描述设备状态，不与反馈数据是否有效混用。 */
#define MOTOR_STATE_ENABLED            (1UL << 0)
#define MOTOR_STATE_RUNNING            (1UL << 1)
#define MOTOR_STATE_TARGET_REACHED     (1UL << 2)
#define MOTOR_STATE_FAULT              (1UL << 3)
#define MOTOR_STATE_BUSY               (1UL << 4)

/* 统一错误语义，驱动层不得把总线错误误报为成功。 */
enum motor_result {
    MOTOR_OK = 0,
    MOTOR_ERR_INVALID = -1,
    MOTOR_ERR_NOT_INITIALIZED = -2,
    MOTOR_ERR_NOT_IMPLEMENTED = -3,
    MOTOR_ERR_TIMEOUT = -4,
    MOTOR_ERR_IO = -5,
    MOTOR_ERR_PROTOCOL = -6,
    MOTOR_ERR_DEVICE = -7,
    MOTOR_ERR_BUSY = -8,
    MOTOR_ERR_RANGE = -9,
    MOTOR_ERR_FAULT = -10,
    MOTOR_ERR_NOT_CONFIGURED = -11,
};

/*
 * 电机反馈快照。
 * valid_fields 表示哪些数值字段来自本次成功读取；state_flags 表示设备状态。
 * 这样可以区分“真实读到 0”和“该字段没有读取或设备不支持”。
 */
struct motor_status {
    uint32_t valid_fields;
    uint32_t state_flags;
    uint32_t alarm_code;
    int64_t position;
    int32_t velocity;
    int32_t current;
    int32_t temperature;
};

/* 公共生命周期和安全操作。 */
struct motor_ops {
    motor_capability_mask_t capability_mask;
    /* init 是必选回调；motor_base_init 会检查其它能力与回调是否一致。 */
    int (*init)(struct motor_base *me);
    int (*deinit)(struct motor_base *me);
    int (*enable)(struct motor_base *me);
    int (*disable)(struct motor_base *me);
    int (*stop)(struct motor_base *me);
    int (*quick_stop)(struct motor_base *me);
    int (*reset)(struct motor_base *me);
    int (*clear_fault)(struct motor_base *me);
};

/* 运动意图接口，参数使用具体设备的原生单位。 */
struct motor_motion_ops {
    motor_capability_mask_t capability_mask;
    int (*move_relative)(struct motor_base *me, int64_t position);
    int (*move_relative_degrees)(struct motor_base *me, int32_t degrees);
    int (*move_absolute_degrees)(struct motor_base *me, int32_t degrees);
    int (*move_absolute)(struct motor_base *me, int64_t position);
    int (*set_velocity)(struct motor_base *me, int32_t velocity);
    int (*set_acceleration)(struct motor_base *me, uint32_t acceleration);
    int (*set_deceleration)(struct motor_base *me, uint32_t deceleration);
    int (*home)(struct motor_base *me);
};

/* 反馈接口；读取接口未实现时必须返回 MOTOR_ERR_NOT_IMPLEMENTED。 */
struct motor_feedback_ops {
    motor_capability_mask_t capability_mask;
    int (*get_position)(struct motor_base *me, int64_t *position);
    int (*get_encoder_position)(struct motor_base *me, int64_t *position);
    int (*get_velocity)(struct motor_base *me, int32_t *velocity);
    int (*get_current)(struct motor_base *me, int32_t *current);
    int (*get_temperature)(struct motor_base *me, int32_t *temperature);
    int (*get_alarm)(struct motor_base *me, uint32_t *alarm);
    int (*get_status)(struct motor_base *me, struct motor_status *status);
};

/* 参数配置接口，不把设备专属参数强行塞入公共 motor_ops。 */
struct motor_config_ops {
    motor_capability_mask_t capability_mask;
    int (*set_mode)(struct motor_base *me, uint32_t mode);
    int (*get_mode)(struct motor_base *me, uint32_t *mode);
    int (*set_position)(struct motor_base *me, int64_t position);
    int (*set_zero)(struct motor_base *me);
    int (*save_parameters)(struct motor_base *me);
    int (*read_parameter)(struct motor_base *me, uint16_t address, uint32_t *value);
    int (*write_parameter)(struct motor_base *me, uint16_t address, uint32_t value);
};

struct motor_base {
    const char *name;
    motor_capability_mask_t capabilities;
    const struct motor_ops *ops;
    const struct motor_motion_ops *motion_ops;
    const struct motor_feedback_ops *feedback_ops;
    const struct motor_config_ops *config_ops;

    /*
     * 生命周期状态：is_constructed 表示对象和互斥锁已构造；
     * driver_init_attempted 表示驱动 init 已被调用，即使它返回失败，
     * deinit 仍会被调用以回收可能已经部分创建的硬件资源。
     */
    bool is_constructed;
    bool driver_init_attempted;
    bool is_initialized;

    /* 这些字段是软件影子状态，不代表设备实时反馈。 */
    bool commanded_enabled;
    bool motion_requested;
    int last_error;

    /* 每个电机对象独立加锁，锁覆盖完整驱动操作和缓存更新。 */
    SemaphoreHandle_t mutex;
};

/*
 * 对象首次构造前必须为零初始化（静态存储或显式 {0}）。
 * 构造中的对象不能再次构造；必须先 motor_deinit() 成功释放。
 */
int motor_base_init(struct motor_base *me, const char *name,
                    const struct motor_ops *ops,
                    const struct motor_motion_ops *motion_ops,
                    const struct motor_feedback_ops *feedback_ops,
                    const struct motor_config_ops *config_ops);
bool motor_has_capability(const struct motor_base *me,
                          motor_capability_mask_t capability);

/* init 仅允许对已构造对象调用一次；init 失败后先 deinit 再重新构造。 */
int motor_init(struct motor_base *me);
/* deinit 可清理尚未启动或 init 曾失败的对象；调用前须停止所有并发访问任务。 */
int motor_deinit(struct motor_base *me);
int motor_enable(struct motor_base *me);
int motor_disable(struct motor_base *me);
int motor_stop(struct motor_base *me);
int motor_quick_stop(struct motor_base *me);
int motor_reset(struct motor_base *me);
int motor_clear_fault(struct motor_base *me);

int motor_move_relative(struct motor_base *me, int64_t position);
int motor_move_relative_degrees(struct motor_base *me, int32_t degrees);
int motor_move_absolute_degrees(struct motor_base *me, int32_t degrees);
int motor_move_absolute(struct motor_base *me, int64_t position);
int motor_set_velocity(struct motor_base *me, int32_t velocity);
int motor_set_acceleration(struct motor_base *me, uint32_t acceleration);
int motor_set_deceleration(struct motor_base *me, uint32_t deceleration);
int motor_home(struct motor_base *me);

int motor_get_status(struct motor_base *me, struct motor_status *status);
int motor_get_velocity(struct motor_base *me, int32_t *velocity);
int motor_get_position(struct motor_base *me, int64_t *position);
int motor_get_encoder_position(struct motor_base *me, int64_t *position);
int motor_get_current(struct motor_base *me, int32_t *current);
int motor_get_temperature(struct motor_base *me, int32_t *temperature);
int motor_get_alarm(struct motor_base *me, uint32_t *alarm);

int motor_set_mode(struct motor_base *me, uint32_t mode);
int motor_get_mode(struct motor_base *me, uint32_t *mode);
int motor_set_position(struct motor_base *me, int64_t position);
int motor_set_zero(struct motor_base *me);
int motor_save_parameters(struct motor_base *me);
int motor_read_parameter(struct motor_base *me, uint16_t address, uint32_t *value);
int motor_write_parameter(struct motor_base *me, uint16_t address, uint32_t value);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BASE_H */
