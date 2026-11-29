/**
 * @file    host_transport.h
 * @brief   上位机协议的固定容量、非阻塞传输抽象。
 *
 * 本模块只负责两件事：
 * 1. 把 USART1/DMA+IDLE 等上层得到的字节流交给 host_protocol_parser，
 *    并把完整帧放入固定容量的接收事件队列；
 * 2. 把完整协议帧预先序列化后放入固定容量的发送队列。
 *
 * 本模块不依赖 HAL、FreeRTOS、UART 或电机驱动，不申请动态内存，也不等待
 * 任何锁。所有函数都是非阻塞的。调用者必须保证同一个对象不会被多个并发
 * 执行上下文同时修改；如果 feed_rx 在 ISR 中调用，队列消费端应由上层使用
 * 合适的 ISR-safe 交接方式保护。本模块本身不执行电机操作。
 */
#ifndef HOST_TRANSPORT_H
#define HOST_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

#include "host_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 固定容量限制。队列中的每个元素均保存一份完整对象，不保存外部指针。
 * 这些值是 ABI/API 的一部分，后续 USART1 接入不得依赖动态扩容。
 */
#define HOST_TRANSPORT_RX_FRAME_CAPACITY       8U
#define HOST_TRANSPORT_TX_PRIORITY_CAPACITY    8U
#define HOST_TRANSPORT_TX_STATUS_CAPACITY      4U
#define HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY  1U

/* 发送优先级。响应和安全响应共享高优先级 FIFO；诊断分片使用独立有界槽，
 * 不参加状态 latest-wins，也不占普通响应保留容量。 */
enum host_transport_tx_priority {
    HOST_TRANSPORT_TX_PRIORITY_RESPONSE = 0,
    HOST_TRANSPORT_TX_PRIORITY_SAFETY = 1,
    HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC = 2,
    HOST_TRANSPORT_TX_PRIORITY_STATUS = 3
};

/*
 * 返回值：
 * - HOST_TRANSPORT_OK：操作完成；
 * - HOST_TRANSPORT_STATUS_DROPPED：状态帧已入队，但为保留最新状态丢弃了
 *   状态队列中最旧的一帧；这是一个非致命告警，不是失败；
 * - 其他值为失败。坏输入字节流统一返回 HOST_TRANSPORT_ERR_PROTOCOL，
 *   具体的 host_protocol 错误可通过 host_transport_queue_status 查询。
 */
enum host_transport_error {
    HOST_TRANSPORT_OK = 0,
    HOST_TRANSPORT_STATUS_DROPPED = 1,

    HOST_TRANSPORT_ERR_INVALID_ARGUMENT = -1,
    HOST_TRANSPORT_ERR_NOT_INITIALIZED = -2,
    HOST_TRANSPORT_ERR_BUFFER_TOO_SMALL = -3,
    HOST_TRANSPORT_ERR_RX_EMPTY = -4,
    HOST_TRANSPORT_ERR_RX_FULL = -5,
    HOST_TRANSPORT_ERR_TX_EMPTY = -6,
    HOST_TRANSPORT_ERR_TX_QUEUE_FULL = -7,
    HOST_TRANSPORT_ERR_INVALID_PRIORITY = -8,
    HOST_TRANSPORT_ERR_INVALID_FRAME = -9,
    HOST_TRANSPORT_ERR_PROTOCOL = -10
};

struct host_transport_rx_event {
    struct host_protocol_frame frame;
    uint32_t received_at_ms;
    uint8_t timestamp_valid;
};

struct host_transport_tx_slot {
    /* 保留入队时的实际类别；响应和安全帧共用队列，但不能丢失区分。 */
    enum host_transport_tx_priority priority;
    uint16_t length;
    uint8_t data[HOST_PROTOCOL_MAX_FRAME_SIZE];
};

/* 可供诊断、统计和上层丢弃策略使用的队列快照。 */
struct host_transport_queue_status {
    size_t rx_count;
    size_t rx_capacity;
    size_t rx_dropped_frames;
    int last_rx_protocol_error;

    size_t tx_priority_count;
    size_t tx_priority_capacity;
    size_t tx_diagnostic_count;
    size_t tx_diagnostic_capacity;
    size_t tx_status_count;
    size_t tx_status_capacity;
    size_t tx_status_dropped_frames;
};

/*
 * 传输对象可以直接放在静态存储区、任务对象或调用者自己的结构体中。
 * host_transport_init() 会清空对象中的解析器、接收队列和发送队列。
 */
struct host_transport {
    uint8_t initialized;

    struct host_protocol_parser rx_parser;
    struct host_transport_rx_event rx_events[HOST_TRANSPORT_RX_FRAME_CAPACITY];
    size_t rx_head;
    size_t rx_tail;
    size_t rx_count;
    size_t rx_dropped_frames;
    int last_rx_protocol_error;

    struct host_transport_tx_slot
        tx_priority[HOST_TRANSPORT_TX_PRIORITY_CAPACITY];
    size_t tx_priority_head;
    size_t tx_priority_tail;
    size_t tx_priority_count;

    struct host_transport_tx_slot
        tx_diagnostic[HOST_TRANSPORT_TX_DIAGNOSTIC_CAPACITY];
    size_t tx_diagnostic_head;
    size_t tx_diagnostic_tail;
    size_t tx_diagnostic_count;

    struct host_transport_tx_slot
        tx_status[HOST_TRANSPORT_TX_STATUS_CAPACITY];
    size_t tx_status_head;
    size_t tx_status_tail;
    size_t tx_status_count;
    size_t tx_status_dropped_frames;
};

/* 初始化或重新初始化一个传输对象；重新初始化会丢弃所有未处理帧。 */
int host_transport_init(struct host_transport *transport);

/*
 * 输入任意长度的 RX 字节流。支持半帧、粘包、连续多帧以及坏帧后的重新同步。
 *
 * 完整且合法的帧进入 RX 事件队列；RX 队列满时丢弃新到达的完整帧并返回
 * HOST_TRANSPORT_ERR_RX_FULL。输入中存在 CRC、长度或其他协议错误时，坏帧
 * 会由 host_protocol_parser 丢弃，返回 HOST_TRANSPORT_ERR_PROTOCOL；后续合法
 * 帧仍会继续入队。零长度输入是合法的空操作。
 */
int host_transport_feed_rx(struct host_transport *transport,
                           const uint8_t *data,
                           size_t length);

/* 带有 UART 接收事件时间戳的输入接口；同一输入块中的帧共享该时间戳。 */
int host_transport_feed_rx_at(struct host_transport *transport,
                              const uint8_t *data,
                              size_t length,
                              uint32_t received_at_ms);

/* 非阻塞地查看 FIFO 中 offset 位置的完整 RX 事件，不消费队列元素。 */
int host_transport_peek_rx_event(
    const struct host_transport *transport,
    size_t offset,
    struct host_transport_rx_event *event);

/* 非阻塞地取出一个完整 RX 事件；没有事件时返回 HOST_TRANSPORT_ERR_RX_EMPTY。 */
int host_transport_pop_rx_event(struct host_transport *transport,
                                struct host_transport_rx_event *event);

/* 兼容接口：只返回帧，不提供接收时间戳。 */
int host_transport_pop_rx_frame(struct host_transport *transport,
                                struct host_protocol_frame *frame);

/*
 * 把 frame 立即编码为完整协议帧并复制到 TX 队列。入队后 frame 可立即复用。
 * RESPONSE 和 SAFETY 使用同一个高优先级 FIFO，均先于 DIAGNOSTIC 和 STATUS；
 * DIAGNOSTIC 使用单独的有界 FIFO，满时返回 TX_QUEUE_FULL，不覆盖正在发送的分片；
 * STATUS 仅允许 latest-wins。高优先级队列满时不会丢弃旧响应，返回 TX_QUEUE_FULL。
 * 状态队列满时丢弃最旧状态帧并接纳新状态帧，返回 STATUS_DROPPED。
 */
int host_transport_enqueue_tx_frame(
    struct host_transport *transport,
    const struct host_protocol_frame *frame,
    enum host_transport_tx_priority priority);

/*
 * 取出一个完整、已序列化的 TX 帧。一次调用只输出一帧，绝不输出半帧，
 * 因而调用者可以把返回的数据作为一次不可拆分的发送单元交给 DMA/串口层。
 * buffer 容量不足时不出队，返回 BUFFER_TOO_SMALL；没有待发送帧时返回
 * TX_EMPTY。顺序为高优先级响应/安全 FIFO、诊断分片槽、状态队列。
 */
int host_transport_pop_tx_bytes(struct host_transport *transport,
                                uint8_t *buffer,
                                size_t capacity,
                                size_t *length);

/*
 * 查看当前最高优先级 TX 帧但不出队。priority 返回实际队列类别，
 * 可用于 DMA 适配层在启动发送前保持队列帧不被错误丢弃。
 */
int host_transport_peek_tx_bytes(
    const struct host_transport *transport,
    uint8_t *buffer,
    size_t capacity,
    size_t *length,
    enum host_transport_tx_priority *priority);

/*
 * 提交 peek_tx_bytes 返回的队首帧。调用者必须在同一非抢占临界区内
 * 紧接 peek 后调用；该函数只出队，不复制数据。
 */
int host_transport_commit_tx_frame(struct host_transport *transport);

/* 丢弃当前所有待发送状态帧；响应、安全帧和诊断分片不受影响。 */
int host_transport_drop_status_queue(struct host_transport *transport,
                                     size_t *dropped);

/* 读取当前队列容量、占用量、丢帧统计和最近一次 RX 协议错误。 */
int host_transport_get_queue_status(
    const struct host_transport *transport,
    struct host_transport_queue_status *status);

#ifdef __cplusplus
}
#endif

#endif /* HOST_TRANSPORT_H */
