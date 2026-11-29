/**
 * @file host_health_watchdog.c
 */
#include "host_health_watchdog.h"

#include <stddef.h>

static int component_index(uint32_t component)
{
    switch (component) {
    case HOST_HEALTH_COMPONENT_HOST_SERVICE:
        return 0;
    case HOST_HEALTH_COMPONENT_MOTOR_TASK:
        return 1;
    case HOST_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE:
        return 2;
    default:
        return -1;
    }
}

static bool time_elapsed(uint32_t now_ms, uint32_t then_ms, uint32_t delay_ms)
{
    return (uint32_t)(now_ms - then_ms) >= delay_ms;
}

int host_health_watchdog_init(struct host_health_watchdog *watchdog,
                              uint32_t now_ms,
                              uint32_t progress_window_ms)
{
    if (watchdog == NULL || progress_window_ms == 0U) {
        return -1;
    }
    watchdog->required_mask = HOST_HEALTH_WATCHDOG_REQUIRED_MASK;
    watchdog->progressed_mask = 0U;
    watchdog->seen_mask = 0U;
    watchdog->last_progress_ms = now_ms;
    for (size_t index = 0U;
         index < HOST_HEALTH_WATCHDOG_COMPONENT_COUNT;
         ++index) {
        watchdog->last_progress_ms_by_component[index] = now_ms;
    }
    watchdog->progress_window_ms = progress_window_ms;
    watchdog->feed_count = 0U;
    watchdog->initialized = true;
    watchdog->expired = false;
    watchdog->motion_restore_forbidden = true;
    watchdog->reset_cause = HOST_RESET_CAUSE_UNKNOWN;
    return 0;
}

int host_health_watchdog_mark_progress(struct host_health_watchdog *watchdog,
                                       uint32_t component,
                                       uint32_t now_ms)
{
    if (watchdog == NULL || !watchdog->initialized ||
        (component & watchdog->required_mask) == 0U ||
        (component & ~watchdog->required_mask) != 0U) {
        return -1;
    }
    watchdog->progressed_mask |= component;
    watchdog->last_progress_ms = now_ms;
    for (uint32_t bit = 1U; bit != 0U; bit <<= 1U) {
        int index;

        if ((component & bit) == 0U) {
            continue;
        }
        index = component_index(bit);
        if (index >= 0) {
            watchdog->last_progress_ms_by_component[index] = now_ms;
            watchdog->seen_mask |= bit;
        }
    }
    return 0;
}

enum host_health_watchdog_service_result host_health_watchdog_service(
    struct host_health_watchdog *watchdog,
    uint32_t now_ms)
{
    if (watchdog == NULL || !watchdog->initialized) {
        return HOST_HEALTH_WATCHDOG_EXPIRED;
    }
    if (watchdog->expired) {
        return HOST_HEALTH_WATCHDOG_EXPIRED;
    }
    for (uint32_t bit = 1U; bit != 0U; bit <<= 1U) {
        int index;

        if ((watchdog->required_mask & bit) == 0U ||
            (watchdog->seen_mask & bit) == 0U) {
            continue;
        }
        index = component_index(bit);
        if (index >= 0 &&
            time_elapsed(now_ms, watchdog->last_progress_ms_by_component[index],
                         watchdog->progress_window_ms)) {
            watchdog->expired = true;
            return HOST_HEALTH_WATCHDOG_EXPIRED;
        }
    }
    if (watchdog->progressed_mask != watchdog->required_mask) {
        return HOST_HEALTH_WATCHDOG_WAIT;
    }
    watchdog->progressed_mask = 0U;
    watchdog->feed_count++;
    return HOST_HEALTH_WATCHDOG_FEED;
}

void host_health_watchdog_set_reset_cause(struct host_health_watchdog *watchdog,
                                          enum host_reset_cause cause)
{
    if (watchdog != NULL) {
        watchdog->reset_cause = cause;
    }
}

enum host_reset_cause host_health_watchdog_reset_cause(
    const struct host_health_watchdog *watchdog)
{
    return watchdog == NULL ? HOST_RESET_CAUSE_UNKNOWN : watchdog->reset_cause;
}

bool host_health_watchdog_motion_restore_forbidden(
    const struct host_health_watchdog *watchdog)
{
    return watchdog == NULL || watchdog->motion_restore_forbidden;
}
