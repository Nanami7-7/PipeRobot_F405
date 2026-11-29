/**
 * @file host_iwdg_runtime.c
 * @brief HAL-free IWDG runtime adapter and startup safety policy.
 */
#include "host_iwdg_runtime.h"

#include <string.h>

static int host_iwdg_runtime_init_common(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms,
    uint32_t progress_window_ms,
    host_iwdg_refresh_callback refresh,
    void *refresh_context,
    host_iwdg_reset_cause_callback read_reset_cause,
    void *reset_context,
    const struct host_iwdg_startup_callbacks *startup_callbacks,
    void *startup_context,
    struct host_reset_capture *reset_capture)
{
    enum host_reset_cause cause = HOST_RESET_CAUSE_UNKNOWN;
    bool checkpoint_valid = false;
    bool checkpoint_light_on = false;
    int ret;

    if (runtime == NULL || progress_window_ms == 0U || refresh == NULL ||
        read_reset_cause == NULL) {
        return HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT;
    }

    memset(runtime, 0, sizeof(*runtime));
    ret = host_health_watchdog_init(&runtime->policy, now_ms,
                                    progress_window_ms);
    if (ret != 0) {
        return HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT;
    }

    runtime->refresh = refresh;
    runtime->read_reset_cause = read_reset_cause;
    runtime->context = refresh_context;
    runtime->refresh_context = refresh_context;
    runtime->reset_context = reset_context;
    runtime->startup_context = startup_context;
    runtime->reset_capture = reset_capture;

    /* This lock is asserted before any optional restore callback is used. */
    runtime->startup.motion_restore_forbidden = true;

    /* The first startup action is always a best-effort physical safe stop. */
    if (startup_callbacks != NULL &&
        startup_callbacks->disable_motion != NULL) {
        ret = startup_callbacks->disable_motion(startup_context);
        runtime->startup.motion_disable_error = ret;
        if (ret != 0) {
            runtime->initialized = false;
            return HOST_IWDG_RUNTIME_ERR_STARTUP_SAFETY;
        }
    }
    runtime->startup.motion_outputs_disabled = true;

    ret = runtime->read_reset_cause(runtime->reset_context, &cause);
    runtime->last_reset_cause_error = ret;
    if (ret != 0) {
        /* Motion has already been forced safe even when diagnostics fail. */
        runtime->initialized = false;
        return HOST_IWDG_RUNTIME_ERR_RESET_CAUSE;
    }
    host_health_watchdog_set_reset_cause(&runtime->policy, cause);

    if (startup_callbacks != NULL &&
        startup_callbacks->read_checkpoint != NULL) {
        ret = startup_callbacks->read_checkpoint(startup_context,
                                                  &checkpoint_valid,
                                                  &checkpoint_light_on);
        runtime->startup.checkpoint_error = ret;
        if (ret != 0) {
            /* A normal Flash read failure must degrade to light-off, not boot
             * into a watchdog-feed/reset loop. */
            checkpoint_valid = false;
            checkpoint_light_on = false;
        }
    }
    runtime->startup.checkpoint_valid = checkpoint_valid;
    runtime->startup.checkpoint_camera_light_on = checkpoint_light_on;

    if (startup_callbacks != NULL &&
        startup_callbacks->set_camera_light != NULL) {
        bool desired_light = checkpoint_valid && checkpoint_light_on;

        ret = startup_callbacks->set_camera_light(startup_context,
                                                  desired_light);
        runtime->startup.camera_light_error = ret;
        runtime->startup.camera_light_on = (ret == 0) && desired_light;
        runtime->startup.camera_light_restored = (ret == 0);
    } else {
        /* No platform binding means no claim that a physical output changed. */
        runtime->startup.camera_light_on = false;
        runtime->startup.camera_light_restored = true;
    }

    runtime->initialized = true;
    return 0;
}

int host_iwdg_runtime_init(struct host_iwdg_runtime *runtime,
                           uint32_t now_ms,
                           uint32_t progress_window_ms,
                           host_iwdg_refresh_callback refresh,
                           host_iwdg_reset_cause_callback read_reset_cause,
                           void *context)
{
    return host_iwdg_runtime_init_common(
        runtime, now_ms, progress_window_ms, refresh, context,
        read_reset_cause, context, NULL, context, NULL);
}

int host_iwdg_runtime_init_with_startup(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms,
    uint32_t progress_window_ms,
    host_iwdg_refresh_callback refresh,
    host_iwdg_reset_cause_callback read_reset_cause,
    void *context,
    const struct host_iwdg_startup_callbacks *startup_callbacks)
{
    return host_iwdg_runtime_init_common(
        runtime, now_ms, progress_window_ms, refresh, context,
        read_reset_cause, context, startup_callbacks, context, NULL);
}

int host_iwdg_runtime_init_with_reset_capture(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms,
    uint32_t progress_window_ms,
    host_iwdg_refresh_callback refresh,
    void *refresh_context,
    struct host_reset_capture *reset_capture,
    const struct host_iwdg_startup_callbacks *startup_callbacks,
    void *startup_context)
{
    if (reset_capture == NULL) {
        return HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    return host_iwdg_runtime_init_common(
        runtime, now_ms, progress_window_ms, refresh, refresh_context,
        host_reset_capture_read_cause, reset_capture, startup_callbacks,
        startup_context, reset_capture);
}

int host_iwdg_runtime_mark_progress(struct host_iwdg_runtime *runtime,
                                    uint32_t component,
                                    uint32_t now_ms)
{
    if (runtime == NULL || !runtime->initialized) {
        return HOST_IWDG_RUNTIME_ERR_NOT_INITIALIZED;
    }
    return host_health_watchdog_mark_progress(&runtime->policy, component,
                                              now_ms);
}

int host_iwdg_runtime_report_diagnostic_storage_result(
    struct host_iwdg_runtime *runtime,
    int storage_result,
    uint32_t now_ms)
{
    int ret;

    if (runtime == NULL || !runtime->initialized) {
        return HOST_IWDG_RUNTIME_ERR_NOT_INITIALIZED;
    }

    /* Task liveness is separate from the result of an individual Flash
     * operation.  This prevents a recoverable media error from manufacturing
     * an IWDG reset loop while still recording degradation for diagnostics. */
    ret = host_health_watchdog_mark_progress(
        &runtime->policy, HOST_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE, now_ms);
    if (storage_result != 0) {
        runtime->last_diagnostic_storage_error = storage_result;
        runtime->diagnostic_storage_error_count++;
        runtime->diagnostic_storage_degraded = true;
    }
    return ret;
}

enum host_iwdg_runtime_result host_iwdg_runtime_poll(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms)
{
    enum host_health_watchdog_service_result policy_result;
    int ret;

    if (runtime == NULL || !runtime->initialized) {
        return HOST_IWDG_RUNTIME_ERR_NOT_INITIALIZED;
    }
    if (runtime->policy.expired) {
        return HOST_IWDG_RUNTIME_EXPIRED;
    }

    policy_result = host_health_watchdog_service(&runtime->policy, now_ms);
    if (policy_result == HOST_HEALTH_WATCHDOG_WAIT) {
        return HOST_IWDG_RUNTIME_WAIT;
    }
    if (policy_result == HOST_HEALTH_WATCHDOG_EXPIRED) {
        return HOST_IWDG_RUNTIME_EXPIRED;
    }

    /* The policy granted FEED; only now may the platform callback run. */
    ret = runtime->refresh(runtime->refresh_context);
    if (ret != 0) {
        runtime->last_refresh_error = ret;
        runtime->policy.expired = true;
        return HOST_IWDG_RUNTIME_EXPIRED;
    }

    return HOST_IWDG_RUNTIME_REFRESHED;
}

enum host_reset_cause host_iwdg_runtime_reset_cause(
    const struct host_iwdg_runtime *runtime)
{
    if (runtime == NULL || !runtime->initialized) {
        return HOST_RESET_CAUSE_UNKNOWN;
    }
    return host_health_watchdog_reset_cause(&runtime->policy);
}

uint32_t host_iwdg_runtime_reset_flags(
    const struct host_iwdg_runtime *runtime)
{
    if (runtime == NULL || runtime->reset_capture == NULL) {
        return 0U;
    }
    return runtime->reset_capture->raw_flags;
}

bool host_iwdg_runtime_reset_flags_cleared(
    const struct host_iwdg_runtime *runtime)
{
    return runtime != NULL && runtime->reset_capture != NULL &&
           runtime->reset_capture->captured &&
           runtime->reset_capture->cleared;
}

bool host_iwdg_runtime_motion_restore_forbidden(
    const struct host_iwdg_runtime *runtime)
{
    if (runtime == NULL || !runtime->initialized) {
        return true;
    }
    return runtime->startup.motion_restore_forbidden &&
           host_health_watchdog_motion_restore_forbidden(&runtime->policy);
}

bool host_iwdg_runtime_is_expired(const struct host_iwdg_runtime *runtime)
{
    return runtime == NULL || !runtime->initialized || runtime->policy.expired;
}