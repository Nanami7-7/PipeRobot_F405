#ifndef HOST_SERVICE_H
#define HOST_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "host_dispatch.h"
#include "host_motor_port.h"
#include "host_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_SERVICE_STATUS_PERIOD_MS UINT32_C(500)
#define HOST_SERVICE_WATCHDOG_TIMEOUT_MS UINT32_C(500)
#define HOST_SERVICE_RX_EVENT_BUDGET 4U
/* One slot per concurrently outstanding response Job: normal + user safety. */
#define HOST_SERVICE_PENDING_RESPONSE_CAPACITY 2U
#define HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS 2U
#define HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS UINT32_C(100)

#define HOST_SERVICE_OK 0
#define HOST_SERVICE_STATUS_DROPPED 1
#define HOST_SERVICE_ERR_INVALID_ARGUMENT (-1)
#define HOST_SERVICE_ERR_NOT_INITIALIZED (-2)
#define HOST_SERVICE_ERR_ALREADY_INITIALIZED (-3)
#define HOST_SERVICE_ERR_PORT (-4)
#define HOST_SERVICE_ERR_COMPLETION (-5)
#define HOST_SERVICE_ERR_RESPONSE_FULL (-6)

/*
 * Host service 是 USART1 协议任务使用的纯业务编排对象：
 *
 *   字节流 -> host_transport -> 本对象 -> host_dispatch -> Job Port
 *
 * 本对象不拥有 Job Port 或电机对象，也不访问 UART、DMA 或 FreeRTOS。
 * 初始化对象必须是静态存储对象，或由调用者先以 {0} 清零；活动对象不得
 * 通过再次 init 覆盖。注入的端口可以在 submit 后延迟产生 Completion；
 * 在匹配 Completion 到达前，本对象不会生成成功响应。同步端口仍可在同一
 * 次 service_process 调用中完成，便于兼容现有运行时和测试。所有函数都应
 * 在同一个任务上下文中调用，ISR 只能把收到的字节交接给
 * host_service_feed_rx() 或 host_service_feed_rx_at() 的上层任务。
 */
struct host_service {
    bool initialized;
    struct host_motor_job_port *job_port;
    struct host_watchdog watchdog;
    struct host_dispatch dispatch;
    struct host_transport transport;

    uint32_t status_period_ms;
    uint32_t next_status_ms;
    uint16_t next_status_sequence;

    /*
     * 每类异步 Job 只有一个未完成槽位；状态读取按轴分别限流。
     * 这些槽位只保存 Job 元数据，不保存待处理 Completion。
     */
    bool pending_command_valid;
    struct host_motor_job pending_command;
    bool pending_user_safety_valid;
    struct host_motor_job pending_user_safety;
    bool pending_watchdog_valid;
    struct host_motor_job pending_watchdog;
    bool pending_status_valid[HOST_DISPATCH_AXIS_COUNT];
    struct host_motor_job pending_status[HOST_DISPATCH_AXIS_COUNT];

    /*
     * TX 高优先级队列满时暂存响应。容量 2 对应最多一个普通和一个
     * 用户安全响应 Job；RX 准入同时计入 FIFO 占用和这两个未完成槽位，
     * 因而每个已消费的响应请求始终有一个有界的最终响应位置。
     */
    struct host_protocol_frame pending_responses[
        HOST_SERVICE_PENDING_RESPONSE_CAPACITY];
    size_t pending_response_head;
    size_t pending_response_tail;
    size_t pending_response_count;

    /*
     * 首次 STOP_ALL 后仅重试失败轴；每轴最多两次（初次 + 一次重试）。
     * 端口提交失败也消耗该轴一次尝试，唯一重试至少延迟 100 ms。
     */
    bool watchdog_stop_attempted;
    uint8_t watchdog_stop_attempts[HOST_DISPATCH_AXIS_COUNT];
    uint8_t watchdog_stop_retry_mask;
    uint32_t watchdog_stop_retry_after_ms;
    /* Invalidate an old in-flight stop when CLEAR_WATCHDOG succeeds. */
    uint32_t watchdog_generation;
    uint32_t pending_watchdog_generation;
    int watchdog_stop_results[HOST_DISPATCH_AXIS_COUNT];
    int last_error;
};

/* 使用协议固定的 500 ms 状态周期和 500 ms 看门狗租约初始化服务。 */
int host_service_init(
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_motor_job_port *job_port,
    uint32_t now_ms);

/* 将 USART1 任务收到的任意字节流交给固定容量传输层。 */
int host_service_feed_rx(
    struct host_service *service,
    const uint8_t *data,
    size_t length);

/* 带接收时刻的接口；运行时应由 USART1 DMA/IDLE 接收适配层使用。 */
int host_service_feed_rx_at(
    struct host_service *service,
    const uint8_t *data,
    size_t length,
    uint32_t received_at_ms);

/*
 * 在任务上下文中处理最多 HOST_SERVICE_RX_EVENT_BUDGET 个 RX event，并在
 * 到期时生成三轴状态上报。HEARTBEAT 不生成响应；普通响应进入高优先级
 * 发送队列或有界 pending FIFO，状态帧进入低优先级状态队列。函数不会等待
 * UART，也不会直接从 ISR 调用电机接口。
 */
int host_service_process(struct host_service *service, uint32_t now_ms);

/* 立即生成一次轴 1、2、3 的 type=0x82 状态帧。 */
int host_service_publish_status(
    struct host_service *service,
    uint32_t now_ms);

/* 取出一帧完整、已编码的发送数据；返回值沿用 host_transport。 */
int host_service_pop_tx_bytes(
    struct host_service *service,
    uint8_t *buffer,
    size_t capacity,
    size_t *length);

/* 读取最近一次服务错误；成功处理后保持为 HOST_SERVICE_OK。 */
int host_service_last_error(const struct host_service *service);

#ifdef __cplusplus
}
#endif

#endif /* HOST_SERVICE_H */
