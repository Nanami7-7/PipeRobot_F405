#include "diagnostics_prefault.h"

#include <stdio.h>
#include <string.h>

#define CHECK(expression) do { \
    if (!(expression)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expression); \
        return 1; \
    } \
} while (0)

static struct diagnostics_prefault_sample sample_at(uint32_t timestamp_ms)
{
    struct diagnostics_prefault_sample sample = {0};

    sample.timestamp_ms = timestamp_ms;
    sample.axes[0].position = (int64_t)timestamp_ms;
    sample.axes[1].velocity = (int32_t)timestamp_ms + 1;
    sample.axes[2].alarm_code = timestamp_ms + 2U;
    sample.axis4.target_rpm = timestamp_ms + 3U;
    sample.axis4.voltage_mV = timestamp_ms + 4U;
    sample.axis4.fault_code = timestamp_ms + 5U;
    sample.aux.request = (uint8_t)(timestamp_ms & UINT32_C(0xFF));
    sample.aux.state = (uint8_t)((timestamp_ms + 1U) & UINT32_C(0xFF));
    sample.aux.output_bits = (uint8_t)((timestamp_ms + 2U) & UINT32_C(0xFF));
    sample.aux.dead_time_ms = (uint16_t)(timestamp_ms + 3U);
    sample.aux.last_error = (int16_t)(timestamp_ms & UINT32_C(0x7FFF));
    sample.health.heartbeat = timestamp_ms + 6U;
    sample.health.watchdog_state = timestamp_ms + 7U;
    sample.health.task_health = timestamp_ms + 8U;
    return sample;
}

static int test_empty_ring(void)
{
    struct diagnostics_prefault history;
    struct diagnostics_prefault_sample output[1];
    size_t count = SIZE_MAX;

    diagnostics_prefault_init(&history);
    CHECK(diagnostics_prefault_count(&history) == 0U);
    CHECK(!diagnostics_prefault_is_frozen(&history));
    CHECK(diagnostics_prefault_read_snapshot(&history, output, 1U, &count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(count == 0U);
    return 0;
}

static int test_not_full_ring_is_chronological(void)
{
    struct diagnostics_prefault history;
    struct diagnostics_prefault_sample output[3];
    struct diagnostics_prefault_sample sample;
    size_t count = 0U;
    size_t index;

    diagnostics_prefault_init(&history);
    for (index = 0U; index < 3U; ++index) {
        sample = sample_at((uint32_t)(100U + index * 100U));
        CHECK(diagnostics_prefault_push(&history, &sample) ==
              DIAGNOSTICS_PREFAULT_OK);
    }

    CHECK(diagnostics_prefault_count(&history) == 3U);
    CHECK(diagnostics_prefault_read_snapshot(&history, output, 3U, &count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(count == 3U);
    CHECK(output[0].timestamp_ms == 100U);
    CHECK(output[1].timestamp_ms == 200U);
    CHECK(output[2].timestamp_ms == 300U);
    CHECK(output[1].axes[1].velocity == 201);
    CHECK(output[2].health.task_health == 308U);
    return 0;
}

static int test_100ms_sampling_window(void)
{
    struct diagnostics_prefault history;
    struct diagnostics_prefault_sample output[DIAGNOSTICS_PREFAULT_CAPACITY];
    struct diagnostics_prefault_sample sample;
    size_t count = 0U;
    size_t index;

    diagnostics_prefault_init(&history);

    for (index = 0U; index < DIAGNOSTICS_PREFAULT_CAPACITY; ++index) {
        sample = sample_at((uint32_t)(index * 100U));
        CHECK(diagnostics_prefault_push(&history, &sample) ==
              DIAGNOSTICS_PREFAULT_OK);
    }

    CHECK(diagnostics_prefault_read_snapshot(
              &history, output, DIAGNOSTICS_PREFAULT_CAPACITY, &count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(count == DIAGNOSTICS_PREFAULT_CAPACITY);
    CHECK(output[0].timestamp_ms == 0U);
    CHECK(output[DIAGNOSTICS_PREFAULT_CAPACITY - 1U].timestamp_ms == 6300U);

    for (index = 1U; index < DIAGNOSTICS_PREFAULT_CAPACITY; ++index) {
        CHECK(output[index].timestamp_ms - output[index - 1U].timestamp_ms ==
              100U);
    }

    return 0;
}

static int test_full_ring_overwrites_oldest(void)
{
    struct diagnostics_prefault history;
    struct diagnostics_prefault_sample output[DIAGNOSTICS_PREFAULT_CAPACITY];
    struct diagnostics_prefault_sample sample;
    size_t count = 0U;
    size_t index;

    diagnostics_prefault_init(&history);
    for (index = 0U; index < DIAGNOSTICS_PREFAULT_CAPACITY + 6U; ++index) {
        sample = sample_at((uint32_t)(index * 100U));
        CHECK(diagnostics_prefault_push(&history, &sample) ==
              DIAGNOSTICS_PREFAULT_OK);
    }

    CHECK(diagnostics_prefault_count(&history) == DIAGNOSTICS_PREFAULT_CAPACITY);
    CHECK(diagnostics_prefault_read_snapshot(
              &history, output, DIAGNOSTICS_PREFAULT_CAPACITY, &count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(count == DIAGNOSTICS_PREFAULT_CAPACITY);
    for (index = 0U; index < DIAGNOSTICS_PREFAULT_CAPACITY; ++index) {
        CHECK(output[index].timestamp_ms == (uint32_t)((index + 6U) * 100U));
    }
    return 0;
}

static int test_freeze_is_idempotent(void)
{
    struct diagnostics_prefault history;
    struct diagnostics_prefault_sample sample;
    struct diagnostics_prefault_sample before[2];
    struct diagnostics_prefault_sample after[2];
    size_t before_count = 0U;
    size_t after_count = 0U;

    diagnostics_prefault_init(&history);
    sample = sample_at(100U);
    CHECK(diagnostics_prefault_push(&history, &sample) ==
          DIAGNOSTICS_PREFAULT_OK);
    sample = sample_at(200U);
    CHECK(diagnostics_prefault_push(&history, &sample) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(diagnostics_prefault_freeze(&history) == DIAGNOSTICS_PREFAULT_OK);
    CHECK(diagnostics_prefault_is_frozen(&history));
    CHECK(diagnostics_prefault_read_snapshot(&history, before, 2U, &before_count) ==
          DIAGNOSTICS_PREFAULT_OK);

    CHECK(diagnostics_prefault_freeze(&history) == DIAGNOSTICS_PREFAULT_OK);
    CHECK(diagnostics_prefault_read_snapshot(&history, after, 2U, &after_count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(before_count == after_count);
    CHECK(memcmp(before, after, sizeof(before)) == 0);
    return 0;
}

static int test_push_after_freeze_does_not_change_snapshot(void)
{
    struct diagnostics_prefault history;
    struct diagnostics_prefault_sample sample;
    struct diagnostics_prefault_sample before[1];
    struct diagnostics_prefault_sample after[1];
    struct diagnostics_prefault_sample replacement = sample_at(9999U);
    size_t before_count = 0U;
    size_t after_count = 0U;

    diagnostics_prefault_init(&history);
    sample = sample_at(100U);
    CHECK(diagnostics_prefault_push(&history, &sample) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(diagnostics_prefault_freeze(&history) == DIAGNOSTICS_PREFAULT_OK);
    CHECK(diagnostics_prefault_push(&history, &replacement) ==
          DIAGNOSTICS_PREFAULT_ERR_FROZEN);
    CHECK(diagnostics_prefault_read_snapshot(&history, before, 1U, &before_count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(diagnostics_prefault_read_snapshot(&history, after, 1U, &after_count) ==
          DIAGNOSTICS_PREFAULT_OK);
    CHECK(before_count == 1U && after_count == 1U);
    CHECK(memcmp(before, after, sizeof(before)) == 0);
    CHECK(after[0].timestamp_ms == 100U);
    return 0;
}

int main(void)
{
    CHECK(test_empty_ring() == 0);
    CHECK(test_not_full_ring_is_chronological() == 0);
    CHECK(test_100ms_sampling_window() == 0);
    CHECK(test_full_ring_overwrites_oldest() == 0);
    CHECK(test_freeze_is_idempotent() == 0);
    CHECK(test_push_after_freeze_does_not_change_snapshot() == 0);
    puts("diagnostics prefault tests: PASS");
    return 0;
}
