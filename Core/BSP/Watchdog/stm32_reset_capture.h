#ifndef STM32_RESET_CAPTURE_H
#define STM32_RESET_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "host_reset_capture.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * STM32F4 reset-capture adapter.
 *
 * The adapter reads the reset-latch bits from RCC->CSR, preserves the raw
 * register value, maps the flags understood by the portable watchdog layer,
 * and clears the RCC reset latch only after the raw value has been captured.
 * It never starts, configures, or refreshes the IWDG.
 */
enum stm32_reset_capture_result {
    STM32_RESET_CAPTURE_OK = 0,
    STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT = -1,
    STM32_RESET_CAPTURE_ERR_READ = -2,
    STM32_RESET_CAPTURE_ERR_CLEAR = -3
};

struct stm32_reset_capture {
    /* Embedded object for host_iwdg_runtime_init_with_reset_capture(). */
    struct host_reset_capture host;

    /* Raw RCC->CSR reset bits, not the portable HOST_RESET_FLAG_* values. */
    uint32_t raw_rcc_flags;
    /* Portable flags derived from raw_rcc_flags. */
    uint32_t mapped_host_flags;
    /* Raw flags with no corresponding host_reset_cause representation. */
    uint32_t unmapped_rcc_flags;

    enum host_reset_cause cause;
    int read_error;
    int clear_error;
    int last_error;
    bool captured;
    bool cleared;
};

/* Initializes state and callback wiring; it does not read or clear RCC->CSR. */
int stm32_reset_capture_init(struct stm32_reset_capture *capture);

/* Captures, decodes, then clears the RCC reset flags. */
int stm32_reset_capture_capture(struct stm32_reset_capture *capture);

/* Callback form for host_iwdg_runtime_init_with_startup(). */
int stm32_reset_capture_read_cause(
    void *context,
    enum host_reset_cause *cause);

/* Accessor for host_iwdg_runtime_init_with_reset_capture(). */
struct host_reset_capture *stm32_reset_capture_host(
    struct stm32_reset_capture *capture);

#ifdef __cplusplus
}
#endif

#endif /* STM32_RESET_CAPTURE_H */
