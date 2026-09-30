#ifndef RS485_RX_RING_H
#define RS485_RX_RING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 平台无关的 RS485 接收环形缓冲。生产者和消费者均在任务上下文执行；
 * ISR 只记录 DMA 事件，不直接调用本模块。
 */
struct rs485_rx_ring {
    uint8_t *storage;
    size_t capacity;
    size_t head;
    size_t tail;
    size_t count;
    bool overflow;
};

void rs485_rx_ring_init(struct rs485_rx_ring *ring,
                        uint8_t *storage,
                        size_t capacity);

/* 成功返回 0；容量不足时不写入本批数据，置位溢出并返回 -1。 */
int rs485_rx_ring_push(struct rs485_rx_ring *ring,
                       const uint8_t *data,
                       size_t length);

/* 成功返回 0；空缓冲返回 -1。 */
int rs485_rx_ring_pop(struct rs485_rx_ring *ring, uint8_t *data);

size_t rs485_rx_ring_count(const struct rs485_rx_ring *ring);

void rs485_rx_ring_flush(struct rs485_rx_ring *ring);

bool rs485_rx_ring_overflowed(const struct rs485_rx_ring *ring);
void rs485_rx_ring_clear_overflow(struct rs485_rx_ring *ring);

#endif /* RS485_RX_RING_H */
