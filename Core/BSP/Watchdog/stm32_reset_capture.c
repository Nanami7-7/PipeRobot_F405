#include "stm32_reset_capture.h"

#include "stm32f4xx_hal.h"

/* Reset flags in STM32F405/407 RCC->CSR. */
#define STM32_RESET_CAPTURE_RCC_FLAG_MASK \
    (RCC_CSR_BORRSTF | RCC_CSR_PINRSTF | RCC_CSR_PORRSTF | \
     RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | \
     RCC_CSR_LPWRRSTF)

static uint32_t stm32_reset_capture_map_flags(uint32_t raw_flags)
{
    uint32_t mapped = 0U;

    if ((raw_flags & RCC_CSR_IWDGRSTF) != 0U) {
        mapped |= HOST_RESET_FLAG_IWDG;
    }
    if ((raw_flags & RCC_CSR_WWDGRSTF) != 0U) {
        mapped |= HOST_RESET_FLAG_WWDG;
    }
    if ((raw_flags & RCC_CSR_BORRSTF) != 0U) {
        mapped |= HOST_RESET_FLAG_BOR;
    }
    if ((raw_flags & RCC_CSR_PORRSTF) != 0U) {
        mapped |= HOST_RESET_FLAG_POR;
    }
    if ((raw_flags & RCC_CSR_PINRSTF) != 0U) {
        mapped |= HOST_RESET_FLAG_EXTERNAL;
    }
    if ((raw_flags & RCC_CSR_SFTRSTF) != 0U) {
        mapped |= HOST_RESET_FLAG_SOFTWARE;
    }

    return mapped;
}

static int stm32_reset_capture_read_flags(void *context, uint32_t *flags)
{
    struct stm32_reset_capture *capture = context;
    uint32_t raw_flags;
    uint32_t mapped_flags;

    if (capture == NULL || flags == NULL) {
        return STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }

    raw_flags = RCC->CSR & STM32_RESET_CAPTURE_RCC_FLAG_MASK;
    mapped_flags = stm32_reset_capture_map_flags(raw_flags);

    capture->raw_rcc_flags = raw_flags;
    capture->mapped_host_flags = mapped_flags;
    capture->unmapped_rcc_flags = raw_flags & RCC_CSR_LPWRRSTF;
    capture->read_error = 0;

    /*
     * host_reset_capture_capture() skips its clear callback for zero flags.
     * LPWRRSTF has no portable host cause, so use a private trigger only to
     * ensure the RCC latch is still cleared.  The clear callback restores the
     * externally visible cause to UNKNOWN for an LPWR-only reset.
     */
    *flags = mapped_flags;
    if (raw_flags != 0U && mapped_flags == 0U) {
        *flags = HOST_RESET_FLAG_SOFTWARE;
    }
    return STM32_RESET_CAPTURE_OK;
}

static int stm32_reset_capture_clear_flags(void *context, uint32_t flags)
{
    struct stm32_reset_capture *capture = context;
    uint32_t remaining;

    (void)flags;
    if (capture == NULL) {
        return STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }

    /*
     * For an LPWR-only reset, read_flags uses a private SOFTWARE trigger so
     * the generic capture helper invokes this clear callback. Normalize that
     * private trigger before any caller can inspect the portable host record.
     * The exact hardware value remains in raw_rcc_flags.
     */
    if (capture->mapped_host_flags == 0U) {
        capture->host.raw_flags = 0U;
        capture->host.recognized_flags = 0U;
        capture->host.cause = HOST_RESET_CAUSE_UNKNOWN;
    }

    __HAL_RCC_CLEAR_RESET_FLAGS();
    remaining = RCC->CSR & STM32_RESET_CAPTURE_RCC_FLAG_MASK;
    if (remaining != 0U) {
        capture->clear_error = STM32_RESET_CAPTURE_ERR_CLEAR;
        capture->last_error = STM32_RESET_CAPTURE_ERR_CLEAR;
        return STM32_RESET_CAPTURE_ERR_CLEAR;
    }

    capture->clear_error = 0;
    return STM32_RESET_CAPTURE_OK;
}

int stm32_reset_capture_init(struct stm32_reset_capture *capture)
{
    struct host_reset_capture_io io;
    int ret;

    if (capture == NULL) {
        return STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }

    io.read_flags = stm32_reset_capture_read_flags;
    io.clear_flags = stm32_reset_capture_clear_flags;
    io.context = capture;
    ret = host_reset_capture_init(&capture->host, &io);
    if (ret != HOST_RESET_CAPTURE_OK) {
        return ret;
    }

    capture->raw_rcc_flags = 0U;
    capture->mapped_host_flags = 0U;
    capture->unmapped_rcc_flags = 0U;
    capture->cause = HOST_RESET_CAUSE_UNKNOWN;
    capture->read_error = 0;
    capture->clear_error = 0;
    capture->last_error = 0;
    capture->captured = false;
    capture->cleared = false;
    return STM32_RESET_CAPTURE_OK;
}

int stm32_reset_capture_capture(struct stm32_reset_capture *capture)
{
    int ret;

    if (capture == NULL) {
        return STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }

    ret = host_reset_capture_capture(&capture->host);
    capture->cause = capture->host.cause;
    capture->read_error = capture->host.read_result;
    capture->clear_error = capture->host.clear_result;
    capture->captured = capture->host.captured;
    capture->cleared = capture->host.cleared;
    capture->last_error = ret;
    return ret;
}

int stm32_reset_capture_read_cause(
    void *context,
    enum host_reset_cause *cause)
{
    struct stm32_reset_capture *capture = context;
    int ret;

    if (capture == NULL || cause == NULL) {
        return STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }

    ret = stm32_reset_capture_capture(capture);
    *cause = capture->cause;
    return ret;
}

struct host_reset_capture *stm32_reset_capture_host(
    struct stm32_reset_capture *capture)
{
    return capture == NULL ? NULL : &capture->host;
}
