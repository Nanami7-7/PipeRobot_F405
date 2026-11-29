/**
 * @file diagnostics_prefault.h
 * @brief Fixed-size RAM-only pre-fault history and frozen snapshot.
 *
 * The caller supplies samples and timestamps.  This module does not sample,
 * persist, allocate, use RTOS primitives, or change the Schema 2 model.
 */
#ifndef DIAGNOSTICS_PREFAULT_H
#define DIAGNOSTICS_PREFAULT_H

#include "diagnostics.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DIAGNOSTICS_PREFAULT_CAPACITY (64U)

enum diagnostics_prefault_result {
    DIAGNOSTICS_PREFAULT_OK = 0,
    DIAGNOSTICS_PREFAULT_ERR_INVALID = -1,
    DIAGNOSTICS_PREFAULT_ERR_FROZEN = -2,
    DIAGNOSTICS_PREFAULT_ERR_CAPACITY = -3,
};

/* Auxiliary state aligned with aux_io_status without pulling in its API. */
struct diagnostics_prefault_aux {
    uint8_t request;
    uint8_t state;
    uint8_t output_bits;
    uint8_t reserved;
    uint16_t dead_time_ms;
    int16_t last_error;
};

/* Compact health values sampled by the caller at the same timestamp. */
struct diagnostics_prefault_health {
    uint32_t heartbeat;
    uint32_t watchdog_state;
    uint32_t task_health;
};

/* A zero value is valid data, so capture validity is tracked separately. */
#define DIAGNOSTICS_PREFAULT_VALID_AXIS_1       UINT16_C(1 << 0)
#define DIAGNOSTICS_PREFAULT_VALID_AXIS_2       UINT16_C(1 << 1)
#define DIAGNOSTICS_PREFAULT_VALID_AXIS_3       UINT16_C(1 << 2)
#define DIAGNOSTICS_PREFAULT_VALID_AXIS_4       UINT16_C(1 << 3)
#define DIAGNOSTICS_PREFAULT_VALID_AUX          UINT16_C(1 << 4)
#define DIAGNOSTICS_PREFAULT_VALID_HEARTBEAT    UINT16_C(1 << 5)
#define DIAGNOSTICS_PREFAULT_VALID_WATCHDOG     UINT16_C(1 << 6)
#define DIAGNOSTICS_PREFAULT_VALID_TASK_HEALTH  UINT16_C(1 << 7)

struct diagnostics_prefault_sample {
    uint32_t timestamp_ms;
    uint16_t valid_fields;
    uint16_t reserved;
    struct diagnostics_axis_status axes[DIAGNOSTICS_AXIS_COUNT];
    /* Logical axis 4 uses the existing DC diagnostic field semantics. */
    struct diagnostics_dc_status axis4;
    struct diagnostics_prefault_aux aux;
    struct diagnostics_prefault_health health;
};

struct diagnostics_prefault {
    struct diagnostics_prefault_sample samples[DIAGNOSTICS_PREFAULT_CAPACITY];
    size_t next_write;
    size_t count;
    bool frozen;
};

/* The object is not internally synchronized; the caller serializes access. */

/* Reset the ring to an empty, writable state. */
void diagnostics_prefault_init(struct diagnostics_prefault *history);

/* Store one caller-provided sample; the oldest entry is overwritten at capacity. */
int diagnostics_prefault_push(
    struct diagnostics_prefault *history,
    const struct diagnostics_prefault_sample *sample);

/* Freeze the current contents. Repeated calls are idempotent successful no-ops. */
int diagnostics_prefault_freeze(struct diagnostics_prefault *history);

bool diagnostics_prefault_is_frozen(const struct diagnostics_prefault *history);

size_t diagnostics_prefault_count(const struct diagnostics_prefault *history);

/*
 * Copy the current contents from oldest to newest.  The caller owns `out`.
 * If capacity is too small, no entries are copied and ERR_CAPACITY is returned.
 */
int diagnostics_prefault_read_snapshot(
    const struct diagnostics_prefault *history,
    struct diagnostics_prefault_sample *out,
    size_t capacity,
    size_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* DIAGNOSTICS_PREFAULT_H */
