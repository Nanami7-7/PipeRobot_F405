#ifndef HOST_RESET_CAPTURE_H
#define HOST_RESET_CAPTURE_H

#include <stddef.h>

#include <stdbool.h>
#include <stdint.h>

#include "host_health_watchdog.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * These bits deliberately use a board-neutral representation.  A platform
 * adapter maps MCU reset status-register bits to this set before handing them
 * to the capture object.
 */
#define HOST_RESET_FLAG_IWDG     UINT32_C(0x00000001)
#define HOST_RESET_FLAG_WWDG     UINT32_C(0x00000002)
#define HOST_RESET_FLAG_BOR      UINT32_C(0x00000004)
#define HOST_RESET_FLAG_POR      UINT32_C(0x00000008)
#define HOST_RESET_FLAG_EXTERNAL UINT32_C(0x00000010)
#define HOST_RESET_FLAG_SOFTWARE UINT32_C(0x00000020)

#define HOST_RESET_FLAG_KNOWN_MASK \
    (HOST_RESET_FLAG_IWDG | HOST_RESET_FLAG_WWDG | HOST_RESET_FLAG_BOR | \
     HOST_RESET_FLAG_POR | HOST_RESET_FLAG_EXTERNAL | HOST_RESET_FLAG_SOFTWARE)

typedef int (*host_reset_flags_read_callback)(void *context,
                                               uint32_t *flags);
typedef int (*host_reset_flags_clear_callback)(void *context,
                                                uint32_t flags);

struct host_reset_capture_io {
    host_reset_flags_read_callback read_flags;
    host_reset_flags_clear_callback clear_flags;
    void *context;
};

enum host_reset_capture_result {
    HOST_RESET_CAPTURE_OK = 0,
    HOST_RESET_CAPTURE_ERR_INVALID_ARGUMENT = -1,
    HOST_RESET_CAPTURE_ERR_READ = -2,
    HOST_RESET_CAPTURE_ERR_CLEAR = -3
};

struct host_reset_capture {
    struct host_reset_capture_io io;
    uint32_t raw_flags;
    uint32_t recognized_flags;
    enum host_reset_cause cause;
    int read_result;
    int clear_result;
    bool captured;
    bool cleared;
};

/*
 * If several MCU flags are latched, the most actionable reset source wins.
 * Watchdog flags take precedence over power/line flags, which in turn take
 * precedence over software/external flags.  raw_flags remains available for
 * post-reset diagnostics so no information is discarded.
 */
static inline enum host_reset_cause host_reset_capture_decode(
    uint32_t flags)
{
    if ((flags & HOST_RESET_FLAG_IWDG) != 0U) {
        return HOST_RESET_CAUSE_IWDG;
    }
    if ((flags & HOST_RESET_FLAG_WWDG) != 0U) {
        return HOST_RESET_CAUSE_WWDG;
    }
    if ((flags & HOST_RESET_FLAG_BOR) != 0U) {
        return HOST_RESET_CAUSE_BROWN_OUT;
    }
    if ((flags & HOST_RESET_FLAG_POR) != 0U) {
        return HOST_RESET_CAUSE_POWER_ON;
    }
    if ((flags & HOST_RESET_FLAG_EXTERNAL) != 0U) {
        return HOST_RESET_CAUSE_EXTERNAL;
    }
    if ((flags & HOST_RESET_FLAG_SOFTWARE) != 0U) {
        return HOST_RESET_CAUSE_SOFTWARE;
    }
    return HOST_RESET_CAUSE_UNKNOWN;
}

static inline int host_reset_capture_init(
    struct host_reset_capture *capture,
    const struct host_reset_capture_io *io)
{
    if (capture == NULL || io == NULL || io->read_flags == NULL ||
        io->clear_flags == NULL) {
        return HOST_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }
    capture->io = *io;
    capture->raw_flags = 0U;
    capture->recognized_flags = 0U;
    capture->cause = HOST_RESET_CAUSE_UNKNOWN;
    capture->read_result = 0;
    capture->clear_result = 0;
    capture->captured = false;
    capture->cleared = false;
    return HOST_RESET_CAPTURE_OK;
}

static inline int host_reset_capture_capture(
    struct host_reset_capture *capture)
{
    uint32_t flags = 0U;
    int ret;

    if (capture == NULL || capture->io.read_flags == NULL ||
        capture->io.clear_flags == NULL) {
        return HOST_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }

    ret = capture->io.read_flags(capture->io.context, &flags);
    capture->read_result = ret;
    if (ret != 0) {
        capture->captured = false;
        capture->cleared = false;
        return HOST_RESET_CAPTURE_ERR_READ;
    }

    capture->raw_flags = flags;
    capture->recognized_flags = flags & HOST_RESET_FLAG_KNOWN_MASK;
    capture->cause = host_reset_capture_decode(flags);
    capture->captured = true;

    if (flags == 0U) {
        capture->clear_result = 0;
        capture->cleared = true;
        return HOST_RESET_CAPTURE_OK;
    }

    ret = capture->io.clear_flags(capture->io.context, flags);
    capture->clear_result = ret;
    capture->cleared = (ret == 0);
    return ret == 0 ? HOST_RESET_CAPTURE_OK : HOST_RESET_CAPTURE_ERR_CLEAR;
}

/* Adapter suitable for host_iwdg_runtime_init_with_reset_capture(). */
static inline int host_reset_capture_read_cause(
    void *context,
    enum host_reset_cause *cause)
{
    struct host_reset_capture *capture = context;
    int ret;

    if (capture == NULL || cause == NULL) {
        return HOST_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }
    ret = host_reset_capture_capture(capture);
    *cause = capture->cause;
    return ret;
}

#ifdef __cplusplus
}
#endif

#endif /* HOST_RESET_CAPTURE_H */