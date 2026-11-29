#include "diagnostics_prefault.h"

#include <string.h>

static size_t oldest_index(const struct diagnostics_prefault *history)
{
    if (history->count < DIAGNOSTICS_PREFAULT_CAPACITY) {
        return 0U;
    }

    return history->next_write;
}

void diagnostics_prefault_init(struct diagnostics_prefault *history)
{
    if (history == NULL) {
        return;
    }

    memset(history, 0, sizeof(*history));
}

int diagnostics_prefault_push(
    struct diagnostics_prefault *history,
    const struct diagnostics_prefault_sample *sample)
{
    if (history == NULL || sample == NULL) {
        return DIAGNOSTICS_PREFAULT_ERR_INVALID;
    }
    if (history->frozen) {
        return DIAGNOSTICS_PREFAULT_ERR_FROZEN;
    }

    history->samples[history->next_write] = *sample;
    history->next_write =
        (history->next_write + 1U) % DIAGNOSTICS_PREFAULT_CAPACITY;
    if (history->count < DIAGNOSTICS_PREFAULT_CAPACITY) {
        ++history->count;
    }

    return DIAGNOSTICS_PREFAULT_OK;
}

int diagnostics_prefault_freeze(struct diagnostics_prefault *history)
{
    if (history == NULL) {
        return DIAGNOSTICS_PREFAULT_ERR_INVALID;
    }

    history->frozen = true;
    return DIAGNOSTICS_PREFAULT_OK;
}

bool diagnostics_prefault_is_frozen(const struct diagnostics_prefault *history)
{
    return history != NULL && history->frozen;
}

size_t diagnostics_prefault_count(const struct diagnostics_prefault *history)
{
    return history == NULL ? 0U : history->count;
}

int diagnostics_prefault_read_snapshot(
    const struct diagnostics_prefault *history,
    struct diagnostics_prefault_sample *out,
    size_t capacity,
    size_t *out_count)
{
    size_t index;
    size_t offset;

    if (history == NULL || out_count == NULL) {
        return DIAGNOSTICS_PREFAULT_ERR_INVALID;
    }

    *out_count = history->count;
    if (history->count == 0U) {
        return DIAGNOSTICS_PREFAULT_OK;
    }
    if (out == NULL) {
        return DIAGNOSTICS_PREFAULT_ERR_INVALID;
    }
    if (capacity < history->count) {
        return DIAGNOSTICS_PREFAULT_ERR_CAPACITY;
    }

    index = oldest_index(history);
    for (offset = 0U; offset < history->count; ++offset) {
        out[offset] = history->samples[index];
        index = (index + 1U) % DIAGNOSTICS_PREFAULT_CAPACITY;
    }

    return DIAGNOSTICS_PREFAULT_OK;
}
