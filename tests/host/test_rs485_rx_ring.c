#include <stdio.h>
#include <string.h>

#include "rs485_rx_ring.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static int test_push_pop_and_wrap(void)
{
    uint8_t storage[8];
    uint8_t input[] = {0x10U, 0x20U, 0x30U, 0x40U, 0x50U};
    uint8_t wrapped[] = {0x60U, 0x70U, 0x80U};
    uint8_t output[6] = {0};
    struct rs485_rx_ring ring;
    size_t i;

    rs485_rx_ring_init(&ring, storage, sizeof(storage));
    CHECK(rs485_rx_ring_count(&ring) == 0U);
    CHECK(rs485_rx_ring_push(&ring, input, 5U) == 0);
    CHECK(rs485_rx_ring_count(&ring) == 5U);
    for (i = 0U; i < 2U; ++i) {
        CHECK(rs485_rx_ring_pop(&ring, &output[i]) == 0);
    }
    CHECK(rs485_rx_ring_push(&ring, wrapped, sizeof(wrapped)) == 0);
    CHECK(rs485_rx_ring_count(&ring) == 6U);
    for (; i < sizeof(output); ++i) {
        CHECK(rs485_rx_ring_pop(&ring, &output[i]) == 0);
    }
    CHECK(output[0] == 0x10U && output[1] == 0x20U);
    CHECK(output[2] == 0x30U && output[3] == 0x40U);
    CHECK(output[4] == 0x50U && output[5] == 0x60U);
    CHECK(rs485_rx_ring_count(&ring) == 2U);
    CHECK(rs485_rx_ring_pop(&ring, &output[0]) == 0 && output[0] == 0x70U);
    CHECK(rs485_rx_ring_pop(&ring, &output[0]) == 0 && output[0] == 0x80U);
    CHECK(rs485_rx_ring_pop(&ring, &output[0]) != 0);
    return 0;
}

static int test_overflow_is_all_or_nothing(void)
{
    uint8_t storage[4];
    uint8_t initial[] = {1U, 2U, 3U};
    uint8_t too_large[] = {4U, 5U};
    uint8_t value;
    struct rs485_rx_ring ring;

    rs485_rx_ring_init(&ring, storage, sizeof(storage));
    CHECK(rs485_rx_ring_push(&ring, initial, sizeof(initial)) == 0);
    CHECK(rs485_rx_ring_push(&ring, too_large, sizeof(too_large)) != 0);
    CHECK(rs485_rx_ring_overflowed(&ring));
    CHECK(rs485_rx_ring_count(&ring) == sizeof(initial));
    CHECK(rs485_rx_ring_pop(&ring, &value) == 0 && value == 1U);
    CHECK(rs485_rx_ring_pop(&ring, &value) == 0 && value == 2U);
    CHECK(rs485_rx_ring_pop(&ring, &value) == 0 && value == 3U);
    CHECK(rs485_rx_ring_pop(&ring, &value) != 0);
    rs485_rx_ring_clear_overflow(&ring);
    CHECK(!rs485_rx_ring_overflowed(&ring));
    return 0;
}

static int test_flush_and_invalid_inputs(void)
{
    uint8_t storage[4];
    uint8_t value = 0U;
    struct rs485_rx_ring ring;

    rs485_rx_ring_init(&ring, storage, sizeof(storage));
    CHECK(rs485_rx_ring_push(&ring, NULL, 0U) == 0);
    CHECK(rs485_rx_ring_push(NULL, &value, 1U) != 0);
    CHECK(rs485_rx_ring_pop(&ring, NULL) != 0);
    CHECK(rs485_rx_ring_push(&ring, &value, 1U) == 0);
    rs485_rx_ring_flush(&ring);
    CHECK(rs485_rx_ring_count(&ring) == 0U);
    CHECK(!rs485_rx_ring_overflowed(&ring));
    CHECK(rs485_rx_ring_pop(&ring, &value) != 0);
    return 0;
}

int main(void)
{
    CHECK(test_push_pop_and_wrap() == 0);
    CHECK(test_overflow_is_all_or_nothing() == 0);
    CHECK(test_flush_and_invalid_inputs() == 0);
    return 0;
}
