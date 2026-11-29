#ifndef HOST_IWDG_RUNTIME_H
#define HOST_IWDG_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "host_health_watchdog.h"
#include "host_reset_capture.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int (*host_iwdg_refresh_callback)(void *context);
typedef int (*host_iwdg_reset_cause_callback)(
    void *context,
    enum host_reset_cause *cause);

typedef int (*host_iwdg_motion_disable_callback)(void *context);
typedef int (*host_iwdg_checkpoint_callback)(void *context,
                                              bool *valid,
                                              bool *camera_light_on);
typedef int (*host_iwdg_camera_light_callback)(void *context, bool enabled);

struct host_iwdg_startup_callbacks {
    /* Must leave every motion output inactive before initialization succeeds. */
    host_iwdg_motion_disable_callback disable_motion;
    /* Reads only the checkpoint needed for safe light restoration. */
    host_iwdg_checkpoint_callback read_checkpoint;
    /* Called with the checkpoint light request, or false when invalid. */
    host_iwdg_camera_light_callback set_camera_light;
};

struct host_iwdg_startup_state {
    bool motion_outputs_disabled;
    bool motion_restore_forbidden;
    bool checkpoint_valid;
    bool checkpoint_camera_light_on;
    bool camera_light_on;
    bool camera_light_restored;
    int motion_disable_error;
    int checkpoint_error;
    int camera_light_error;
};

enum host_iwdg_runtime_result {
    HOST_IWDG_RUNTIME_WAIT = 0,
    HOST_IWDG_RUNTIME_REFRESHED = 1,
    HOST_IWDG_RUNTIME_EXPIRED = 2,
    HOST_IWDG_RUNTIME_ERR_INVALID_ARGUMENT = -1,
    HOST_IWDG_RUNTIME_ERR_NOT_INITIALIZED = -2,
    HOST_IWDG_RUNTIME_ERR_RESET_CAUSE = -3,
    HOST_IWDG_RUNTIME_ERR_STARTUP_SAFETY = -4
};

struct host_iwdg_runtime {
    struct host_health_watchdog policy;
    host_iwdg_refresh_callback refresh;
    host_iwdg_reset_cause_callback read_reset_cause;
    void *context;
    void *refresh_context;
    void *reset_context;
    void *startup_context;
    int last_refresh_error;
    int last_reset_cause_error;
    int last_diagnostic_storage_error;
    uint32_t diagnostic_storage_error_count;
    bool diagnostic_storage_degraded;
    struct host_iwdg_startup_state startup;
    struct host_reset_capture *reset_capture;
    bool initialized;
};

int host_iwdg_runtime_init(struct host_iwdg_runtime *runtime,
                           uint32_t now_ms,
                           uint32_t progress_window_ms,
                           host_iwdg_refresh_callback refresh,
                           host_iwdg_reset_cause_callback read_reset_cause,
                           void *context);

/* Extended startup path with explicit motion and light safety callbacks. */
int host_iwdg_runtime_init_with_startup(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms,
    uint32_t progress_window_ms,
    host_iwdg_refresh_callback refresh,
    host_iwdg_reset_cause_callback read_reset_cause,
    void *context,
    const struct host_iwdg_startup_callbacks *startup_callbacks);

/* Same policy, using raw reset-flag capture and read/clear injection. */
int host_iwdg_runtime_init_with_reset_capture(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms,
    uint32_t progress_window_ms,
    host_iwdg_refresh_callback refresh,
    void *refresh_context,
    struct host_reset_capture *reset_capture,
    const struct host_iwdg_startup_callbacks *startup_callbacks,
    void *startup_context);

int host_iwdg_runtime_mark_progress(struct host_iwdg_runtime *runtime,
                                    uint32_t component,
                                    uint32_t now_ms);

/* A failed ordinary storage operation is still a live storage-task tick. */
int host_iwdg_runtime_report_diagnostic_storage_result(
    struct host_iwdg_runtime *runtime,
    int storage_result,
    uint32_t now_ms);

enum host_iwdg_runtime_result host_iwdg_runtime_poll(
    struct host_iwdg_runtime *runtime,
    uint32_t now_ms);

enum host_reset_cause host_iwdg_runtime_reset_cause(
    const struct host_iwdg_runtime *runtime);

uint32_t host_iwdg_runtime_reset_flags(
    const struct host_iwdg_runtime *runtime);

bool host_iwdg_runtime_reset_flags_cleared(
    const struct host_iwdg_runtime *runtime);

bool host_iwdg_runtime_motion_restore_forbidden(
    const struct host_iwdg_runtime *runtime);

bool host_iwdg_runtime_is_expired(const struct host_iwdg_runtime *runtime);

#ifdef __cplusplus
}
#endif

#endif /* HOST_IWDG_RUNTIME_H */