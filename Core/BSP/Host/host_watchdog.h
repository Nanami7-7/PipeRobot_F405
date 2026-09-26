#ifndef HOST_WATCHDOG_H
#define HOST_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 看门狗状态。首次合法心跳前不会因为超时进入锁存。 */
enum host_watchdog_state {
    HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT = 0,
    HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE = 1,
    HOST_WATCHDOG_STATE_WATCHDOG_LATCHED = 2,
    HOST_WATCHDOG_STATE_INVALID = -1
};

/* API 返回值；poll() 在本次调用刚刚锁存时返回 HOST_WATCHDOG_EVENT_LATCHED。 */
enum host_watchdog_result {
    HOST_WATCHDOG_OK = 0,
    HOST_WATCHDOG_EVENT_LATCHED = 1,
    HOST_WATCHDOG_ERR_INVALID_ARGUMENT = -1,
    HOST_WATCHDOG_ERR_INVALID_TIMEOUT = -2,
    HOST_WATCHDOG_ERR_NOT_INITIALIZED = -3,
    HOST_WATCHDOG_ERR_NOT_READY = -4,
    HOST_WATCHDOG_ERR_NO_RECENT_HEARTBEAT = -5
};

/*
 * 看门狗状态对象不拥有外部资源，也不进行动态内存分配。
 * now_ms 使用 uint32_t 毫秒计数，内部使用无符号差值支持计数器回绕。
 */
struct host_watchdog {
    uint32_t timeout_ms;
    uint32_t last_heartbeat_ms;
    enum host_watchdog_state state;
    bool initialized;
};

/* 初始化为 WAIT_FIRST_HEARTBEAT；timeout_ms 必须大于 0。 */
int host_watchdog_init(struct host_watchdog *watchdog,
                       uint32_t now_ms,
                       uint32_t timeout_ms);

/* 仅由已经完成帧、版本、命令和 CRC 校验的 HEARTBEAT 调用。 */
int host_watchdog_on_valid_heartbeat(struct host_watchdog *watchdog,
                                     uint32_t now_ms);

/*
 * 检查当前租约是否超时。
 * 返回 HOST_WATCHDOG_EVENT_LATCHED 仅表示本次调用发生了 ACTIVE -> LATCHED；
 * 已经锁存或尚未收到首个心跳时返回 HOST_WATCHDOG_OK。
 */
int host_watchdog_poll(struct host_watchdog *watchdog, uint32_t now_ms);

/*
 * 清除锁存。只有在 now_ms 时刻仍有近期合法心跳租约时才成功。
 * 清除不会自动恢复使能或运动；在未锁存状态下调用是幂等成功。
 */
int host_watchdog_clear(struct host_watchdog *watchdog, uint32_t now_ms);

/* ready 表示当前处于 HEARTBEAT_ACTIVE，latched 表示当前处于锁存状态。 */
bool host_watchdog_is_ready(const struct host_watchdog *watchdog);
bool host_watchdog_is_latched(const struct host_watchdog *watchdog);
/* 判断指定接收时刻是否仍处于有效 ACTIVE 租约内，不修改状态。 */
bool host_watchdog_lease_active_at(const struct host_watchdog *watchdog,
                                   uint32_t timestamp_ms);
enum host_watchdog_state host_watchdog_get_state(
    const struct host_watchdog *watchdog);

#ifdef __cplusplus
}
#endif

#endif /* HOST_WATCHDOG_H */
