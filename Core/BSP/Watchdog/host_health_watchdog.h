/**
 * @file host_health_watchdog.h
 * @brief 统一健康监控与 IWDG 喂狗准入的纯 C 策略层。
 *
 * 本层不直接依赖 STM32 HAL。平台层只在 service 返回 FEED 时调用
 * HAL_IWDG_Refresh；若任一关键任务没有推进，则不喂狗，让硬件复位
 * 暴露真实故障，而不是把普通 Flash 错误转换成循环复位。
 */
#ifndef HOST_HEALTH_WATCHDOG_H
#define HOST_HEALTH_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_HEALTH_WATCHDOG_REQUIRED_MASK UINT32_C(0x00000007)
#define HOST_HEALTH_WATCHDOG_COMPONENT_COUNT 3U

enum host_health_component {
    HOST_HEALTH_COMPONENT_HOST_SERVICE = 1U << 0,
    HOST_HEALTH_COMPONENT_MOTOR_TASK = 1U << 1,
    HOST_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE = 1U << 2
};

enum host_reset_cause {
    HOST_RESET_CAUSE_UNKNOWN = 0,
    HOST_RESET_CAUSE_POWER_ON,
    HOST_RESET_CAUSE_BROWN_OUT,
    HOST_RESET_CAUSE_EXTERNAL,
    HOST_RESET_CAUSE_SOFTWARE,
    HOST_RESET_CAUSE_IWDG,
    HOST_RESET_CAUSE_WWDG
};

enum host_health_watchdog_service_result {
    HOST_HEALTH_WATCHDOG_WAIT = 0,
    HOST_HEALTH_WATCHDOG_FEED = 1,
    HOST_HEALTH_WATCHDOG_EXPIRED = 2
};

struct host_health_watchdog {
    uint32_t required_mask;
    uint32_t progressed_mask;
    uint32_t seen_mask;
    /* Latest aggregate timestamp retained for diagnostics/backward compatibility. */
    uint32_t last_progress_ms;
    /* Each required component has its own freshness deadline. */
    uint32_t last_progress_ms_by_component[HOST_HEALTH_WATCHDOG_COMPONENT_COUNT];
    uint32_t progress_window_ms;
    uint32_t feed_count;
    bool initialized;
    bool expired;
    bool motion_restore_forbidden;
    enum host_reset_cause reset_cause;
};

int host_health_watchdog_init(struct host_health_watchdog *watchdog,
                              uint32_t now_ms,
                              uint32_t progress_window_ms);
int host_health_watchdog_mark_progress(struct host_health_watchdog *watchdog,
                                       uint32_t component,
                                       uint32_t now_ms);
enum host_health_watchdog_service_result host_health_watchdog_service(
    struct host_health_watchdog *watchdog,
    uint32_t now_ms);

void host_health_watchdog_set_reset_cause(struct host_health_watchdog *watchdog,
                                          enum host_reset_cause cause);
enum host_reset_cause host_health_watchdog_reset_cause(
    const struct host_health_watchdog *watchdog);

/* 安全策略：任何复位后都必须显式收到新的运动命令，不能自动恢复运动。 */
bool host_health_watchdog_motion_restore_forbidden(
    const struct host_health_watchdog *watchdog);

#ifdef __cplusplus
}
#endif

#endif /* HOST_HEALTH_WATCHDOG_H */
