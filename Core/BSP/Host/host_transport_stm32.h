/**
 * @file    host_transport_stm32.h
 * @brief   USART1 DMA+IDLE 传输适配层。
 *
 * 本模块只负责把 STM32 HAL 的 USART1 DMA/IDLE 事件转换为平台无关的
 * host_transport 字节流和完整发送帧。协议解析、命令分发、电机操作均在
 * 任务上下文执行，不在中断回调中完成。
 */
#ifndef HOST_TRANSPORT_STM32_H
#define HOST_TRANSPORT_STM32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "host_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_TRANSPORT_STM32_RX_DMA_CAPACITY 128U
#define HOST_TRANSPORT_STM32_RX_CHUNK_CAPACITY 4U

/*
 * 适配层错误码。底层 host_transport 的协议错误仍由
 * host_transport_stm32_process_rx() 原样返回。
 */
enum host_transport_stm32_error {
    HOST_TRANSPORT_STM32_OK = 0,
    HOST_TRANSPORT_STM32_ERR_INVALID_ARGUMENT = -1,
    HOST_TRANSPORT_STM32_ERR_NOT_INITIALIZED = -2,
    HOST_TRANSPORT_STM32_ERR_ALREADY_BOUND = -3,
    HOST_TRANSPORT_STM32_ERR_NO_DMA = -4,
    HOST_TRANSPORT_STM32_ERR_UART = -5,
    HOST_TRANSPORT_STM32_ERR_RX_BUSY = -6,
    HOST_TRANSPORT_STM32_ERR_TX_BUSY = -7,
    HOST_TRANSPORT_STM32_ERR_RX_QUEUE_FULL = -8
};

struct host_transport_stm32_rx_chunk {
    uint16_t length;
    uint32_t received_at_ms;
    uint8_t timestamp_valid;
    uint8_t data[HOST_TRANSPORT_STM32_RX_DMA_CAPACITY];
};

struct host_transport_stm32 {
    UART_HandleTypeDef *uart;
    struct host_transport *transport;

    uint8_t rx_dma_buffer[HOST_TRANSPORT_STM32_RX_DMA_CAPACITY];
    struct host_transport_stm32_rx_chunk
        rx_chunks[HOST_TRANSPORT_STM32_RX_CHUNK_CAPACITY];
    volatile uint8_t rx_head;
    volatile uint8_t rx_tail;
    volatile uint32_t rx_dropped_chunks;
    volatile uint8_t rx_overflow_pending;
    volatile uint8_t rx_restart_pending;
    /* UART 错误回调只置位；DMA 停止、清错和重启由任务上下文完成。 */
    volatile uint8_t uart_recovery_pending;
    volatile uint32_t uart_error_count;
    volatile int last_rx_error;

    uint8_t tx_dma_buffer[HOST_PROTOCOL_MAX_FRAME_SIZE];
    uint16_t tx_dma_length;
    volatile uint8_t tx_active;
    volatile uint8_t tx_pending;
    /* peek 后待启动 DMA 的帧优先级，仅用于诊断和故障统计。 */
    uint8_t tx_pending_priority;
    volatile uint32_t tx_aborted_count;

    uint8_t initialized;
};

/* 绑定一个 USART1 和一个已初始化的 host_transport。当前工程只允许一个实例。 */
int host_transport_stm32_init(struct host_transport_stm32 *adapter,
                              UART_HandleTypeDef *uart,
                              struct host_transport *transport);

/* 停止当前 DMA 并解除全局 HAL 回调路由。调用前应停止使用适配层的任务。 */
int host_transport_stm32_deinit(struct host_transport_stm32 *adapter);

/* 启动一次 DMA+IDLE 接收。必须在任务上下文或初始化阶段调用。 */
int host_transport_stm32_start_rx(struct host_transport_stm32 *adapter);

/* 在任务上下文提交 ISR 收到的字节块给平台无关传输层。 */
int host_transport_stm32_process_rx(struct host_transport_stm32 *adapter);

/*
 * 在任务上下文把一个完整 TX 帧交给 UART DMA；不会交错发送帧。
 * 如果等待期间出现高优先级响应，会丢弃尚未开始发送的状态帧，避免状态帧阻塞安全响应。
 */
int host_transport_stm32_pump_tx(struct host_transport_stm32 *adapter);

/* TX DMA 正在发送，或有一个因 UART 忙/错误而待重试的帧。 */
bool host_transport_stm32_is_tx_busy(
    const struct host_transport_stm32 *adapter);

/* 由 HAL 弱回调转发的事件入口，便于保持 ISR 与业务逻辑隔离。 */
void host_transport_stm32_on_rx_event(
    struct host_transport_stm32 *adapter,
    uint16_t size,
    HAL_UART_RxEventTypeTypeDef event_type);
void host_transport_stm32_on_tx_complete(
    struct host_transport_stm32 *adapter);
void host_transport_stm32_on_uart_error(
    struct host_transport_stm32 *adapter);

#ifdef __cplusplus
}
#endif

#endif /* HOST_TRANSPORT_STM32_H */
