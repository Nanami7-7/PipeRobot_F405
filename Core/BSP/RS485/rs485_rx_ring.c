#include "rs485_rx_ring.h"

static size_t ring_advance(const struct rs485_rx_ring *ring, size_t index)
{
    index++;
    return index == ring->capacity ? 0U : index;
}

void rs485_rx_ring_init(struct rs485_rx_ring *ring,
                        uint8_t *storage,
                        size_t capacity)
{
    if (ring == NULL) {
        return;
    }

    ring->storage = storage;
    ring->capacity = capacity;
    ring->head = 0U;
    ring->tail = 0U;
    ring->count = 0U;
    ring->overflow = false;
}

int rs485_rx_ring_push(struct rs485_rx_ring *ring,
                       const uint8_t *data,
                       size_t length)
{
    size_t index;
    size_t i;

    if (ring == NULL || ring->storage == NULL || ring->capacity == 0U ||
        (length > 0U && data == NULL)) {
        return -1;
    }
    if (length == 0U) {
        return 0;
    }
    if (length > ring->capacity - ring->count) {
        ring->overflow = true;
        return -1;
    }

    index = ring->head;
    for (i = 0U; i < length; ++i) {
        ring->storage[index] = data[i];
        index = ring_advance(ring, index);
    }
    ring->head = index;
    ring->count += length;
    return 0;
}

int rs485_rx_ring_pop(struct rs485_rx_ring *ring, uint8_t *data)
{
    if (ring == NULL || data == NULL || ring->storage == NULL ||
        ring->capacity == 0U || ring->count == 0U) {
        return -1;
    }

    *data = ring->storage[ring->tail];
    ring->tail = ring_advance(ring, ring->tail);
    ring->count--;
    return 0;
}

size_t rs485_rx_ring_count(const struct rs485_rx_ring *ring)
{
    return ring == NULL ? 0U : ring->count;
}

void rs485_rx_ring_flush(struct rs485_rx_ring *ring)
{
    if (ring == NULL) {
        return;
    }
    ring->head = 0U;
    ring->tail = 0U;
    ring->count = 0U;
    ring->overflow = false;
}

bool rs485_rx_ring_overflowed(const struct rs485_rx_ring *ring)
{
    return ring != NULL && ring->overflow;
}

void rs485_rx_ring_clear_overflow(struct rs485_rx_ring *ring)
{
    if (ring != NULL) {
        ring->overflow = false;
    }
}
