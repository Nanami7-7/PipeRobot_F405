#include <stddef.h>
#include "host_watchdog.h"

static bool heartbeat_is_recent(const struct host_watchdog *watchdog,
                                uint32_t now_ms)
{
    uint32_t elapsed_ms;

    if (watchdog == NULL || !watchdog->initialized ||
        watchdog->state == HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT) {
        return false;
    }

    elapsed_ms = now_ms - watchdog->last_heartbeat_ms;
    return elapsed_ms < watchdog->timeout_ms;
}

int host_watchdog_init(struct host_watchdog *watchdog,
                       uint32_t now_ms,
                       uint32_t timeout_ms)
{
    if (watchdog == NULL) {
        return HOST_WATCHDOG_ERR_INVALID_ARGUMENT;
    }
    if (timeout_ms == 0U) {
        return HOST_WATCHDOG_ERR_INVALID_TIMEOUT;
    }

    watchdog->timeout_ms = timeout_ms;
    watchdog->last_heartbeat_ms = now_ms;
    watchdog->state = HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT;
    watchdog->initialized = true;
    return HOST_WATCHDOG_OK;
}

int host_watchdog_on_valid_heartbeat(struct host_watchdog *watchdog,
                                     uint32_t now_ms)
{
    if (watchdog == NULL) {
        return HOST_WATCHDOG_ERR_INVALID_ARGUMENT;
    }
    if (!watchdog->initialized) {
        return HOST_WATCHDOG_ERR_NOT_INITIALIZED;
    }

    watchdog->last_heartbeat_ms = now_ms;
    if (watchdog->state == HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT) {
        watchdog->state = HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE;
    }

    /* HEARTBEAT 只恢复租约，不自动清除 WATCHDOG_LATCHED。 */
    return HOST_WATCHDOG_OK;
}

int host_watchdog_poll(struct host_watchdog *watchdog, uint32_t now_ms)
{
    uint32_t elapsed_ms;

    if (watchdog == NULL) {
        return HOST_WATCHDOG_ERR_INVALID_ARGUMENT;
    }
    if (!watchdog->initialized) {
        return HOST_WATCHDOG_ERR_NOT_INITIALIZED;
    }
    if (watchdog->state != HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE) {
        return HOST_WATCHDOG_OK;
    }

    elapsed_ms = now_ms - watchdog->last_heartbeat_ms;
    if (elapsed_ms < watchdog->timeout_ms) {
        return HOST_WATCHDOG_OK;
    }

    watchdog->state = HOST_WATCHDOG_STATE_WATCHDOG_LATCHED;
    return HOST_WATCHDOG_EVENT_LATCHED;
}

int host_watchdog_clear(struct host_watchdog *watchdog, uint32_t now_ms)
{
    int poll_result;

    if (watchdog == NULL) {
        return HOST_WATCHDOG_ERR_INVALID_ARGUMENT;
    }
    if (!watchdog->initialized) {
        return HOST_WATCHDOG_ERR_NOT_INITIALIZED;
    }
    if (watchdog->state == HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT) {
        return HOST_WATCHDOG_ERR_NOT_READY;
    }

    /*
     * 让 clear 自身也遵守超时边界，避免在调用者尚未执行 poll() 时
     * 误将已过期租约当成可恢复。ACTIVE 状态到期后仍保持锁存结果。
     */
    poll_result = host_watchdog_poll(watchdog, now_ms);
    if (poll_result < 0) {
        return poll_result;
    }
    if (!heartbeat_is_recent(watchdog, now_ms)) {
        return HOST_WATCHDOG_ERR_NO_RECENT_HEARTBEAT;
    }

    if (watchdog->state == HOST_WATCHDOG_STATE_WATCHDOG_LATCHED) {
        watchdog->state = HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE;
    }
    return HOST_WATCHDOG_OK;
}

bool host_watchdog_is_ready(const struct host_watchdog *watchdog)
{
    return watchdog != NULL && watchdog->initialized &&
           watchdog->state == HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE;
}

bool host_watchdog_is_latched(const struct host_watchdog *watchdog)
{
    return watchdog != NULL && watchdog->initialized &&
           watchdog->state == HOST_WATCHDOG_STATE_WATCHDOG_LATCHED;
}

bool host_watchdog_lease_active_at(const struct host_watchdog *watchdog,
                                   uint32_t timestamp_ms)
{
    return watchdog != NULL && watchdog->initialized &&
           watchdog->state == HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE &&
           (uint32_t)(timestamp_ms - watchdog->last_heartbeat_ms) <
               watchdog->timeout_ms;
}

enum host_watchdog_state host_watchdog_get_state(
    const struct host_watchdog *watchdog)
{
    if (watchdog == NULL || !watchdog->initialized) {
        return HOST_WATCHDOG_STATE_INVALID;
    }
    return watchdog->state;
}
