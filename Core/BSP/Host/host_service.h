#ifndef HOST_SERVICE_H
#define HOST_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "host_aux_service.h"
#include "diagnostics_prefault.h"
#include "host_diagnostic_service.h"
#include "host_dispatch.h"
#include "host_motor_port.h"
#include "host_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HOST_SERVICE_STATUS_PERIOD_MS UINT32_C(500)
/* 预故障「内存采样」周期：只把已缓存的心跳/看门狗/任务健康等 RAM 状态
 * 压入环形缓冲，不访问总线，保持 100 ms 分辨率。 */
#define HOST_SERVICE_PREFAULT_SAMPLE_PERIOD_MS UINT32_C(100)
/* 预故障「总线状态读取」周期。原与采样共用 100 ms：每轴约 8 笔寄存器读
 * （19200 波特率单笔约 9~11 ms），3 轴合计约 260 ms 总线时间，叠加 500 ms
 * 常规状态后总线被占满（>200%），STOP/STOP_ALL 要等约 1 s 才能入总线。
 * 放宽到 500 ms 把占用降到约一半，保证安全操作及时入总线。 */
#define HOST_SERVICE_PREFAULT_STATUS_PERIOD_MS UINT32_C(500)
#define HOST_SERVICE_WATCHDOG_TIMEOUT_MS UINT32_C(500)
/* Motion commands are journaled before execution.  A stalled storage worker
 * must not leave the host waiting forever: after this bound the command is
 * answered with STORAGE and the pending slot is released. */
#define HOST_SERVICE_DURABLE_COMMIT_TIMEOUT_MS UINT32_C(500)
/* A failing diagnostic event must not occupy the storage worker forever: the
 * retry budget is bounded so command journal writes cannot be starved. */
#define HOST_SERVICE_DIAGNOSTIC_EVENT_MAX_RETRIES 5U
#define HOST_SERVICE_DIAGNOSTIC_EVENT_RETRY_MAX_MS UINT32_C(5000)

/* Bench bring-up switch.  1 = motion commands are journaled before execution
 * (production).  0 = execute motion without the external-flash journal, for
 * boards whose W25Q64 is being repaired.  Never ship a 0 build. */
#ifndef HOST_SERVICE_MOTION_JOURNAL_ENABLED
#define HOST_SERVICE_MOTION_JOURNAL_ENABLED 1
#endif
#define HOST_SERVICE_RX_EVENT_BUDGET 4U
/* One slot per concurrently outstanding response Job: normal + user safety. */
#define HOST_SERVICE_PENDING_RESPONSE_CAPACITY 2U
#define HOST_SERVICE_WATCHDOG_STOP_MAX_ATTEMPTS 2U
#define HOST_SERVICE_WATCHDOG_STOP_RETRY_DELAY_MS UINT32_C(100)
#define HOST_SERVICE_FAULT_STOP_MAX_ATTEMPTS 2U
#define HOST_SERVICE_FAULT_STOP_RETRY_DELAY_MS UINT32_C(100)
#define HOST_SERVICE_FAULT_EVENT_CAPACITY \
    (HOST_DISPATCH_LOGICAL_AXIS_COUNT * 2U)

#define HOST_SERVICE_OK 0
#define HOST_SERVICE_STATUS_DROPPED 1
#define HOST_SERVICE_ERR_INVALID_ARGUMENT (-1)
#define HOST_SERVICE_ERR_NOT_INITIALIZED (-2)
#define HOST_SERVICE_ERR_ALREADY_INITIALIZED (-3)
#define HOST_SERVICE_ERR_PORT (-4)
#define HOST_SERVICE_ERR_COMPLETION (-5)
#define HOST_SERVICE_ERR_RESPONSE_FULL (-6)

enum host_internal_safety_kind {
    HOST_INTERNAL_SAFETY_NONE = 0,
    HOST_INTERNAL_SAFETY_WATCHDOG,
    HOST_INTERNAL_SAFETY_FAULT
};

struct host_service_diagnostic_event_slot {
    bool pending;
    bool submitted;
    struct diagnostics_event event;
    uint32_t token;
    uint32_t generation;
    uint32_t retry_after_ms;
    int last_error;
};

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
    /*
     * true 表示由固件自己维持心跳租约（演示/台架模式，无上位机心跳）。
     * 置位后通信看门狗不会锁存，也就不会下发内部 STOP_ALL 打断本地演示。
     * 生产模式保持 false。使用 host_service_set_watchdog_keepalive() 设置。
     */
    bool watchdog_keepalive;
    struct host_motor_job_port *job_port;
    struct host_watchdog watchdog;
    struct host_dispatch dispatch;
    struct host_transport transport;
    /* 第二条主机链路（USART2）。命令同样进入 dispatch，响应与状态帧
     * 广播到两条链路；未绑定（未 init）时为全零，所有发送自动跳过。 */
    struct host_transport transport2;
    struct diagnostics_worker *storage_worker;
    bool require_motion_storage;
    bool pending_durable_valid;
    bool pending_durable_aux;
    uint32_t next_storage_token, pending_durable_token, pending_durable_generation;
    uint32_t pending_durable_at_ms;
    struct host_motor_job pending_durable_job;
    struct host_protocol_frame pending_durable_request;

    /* Optional board-facing extensions; NULL means not attached. */
    struct host_aux_service aux_service;
    struct host_diagnostic_service diagnostic_service;
    uint16_t next_diagnostic_sequence;

    struct diagnostics_prefault prefault_history;
    uint32_t next_prefault_sample_ms;
    uint32_t next_prefault_status_ms;
    uint32_t prefault_task_health;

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
    enum host_internal_safety_kind pending_internal_safety_kind;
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
    uint8_t watchdog_stop_attempts[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
    uint8_t watchdog_stop_retry_mask;
    uint32_t watchdog_stop_retry_after_ms;
    /* Invalidate an old in-flight stop when CLEAR_WATCHDOG succeeds. */
    uint32_t watchdog_generation;
    uint32_t pending_watchdog_generation;
    int watchdog_stop_results[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
    /* Host watchdog safety is idempotent across repeated process passes. */
    bool watchdog_dc_safety_applied;
    int watchdog_dc_stop_result;
    uint32_t safety_generation;
    bool watchdog_aux_safety_applied;
    bool watchdog_diagnostic_recorded;
    bool watchdog_diagnostic_pending;
    bool watchdog_diagnostic_submitted;
    struct diagnostics_event watchdog_diagnostic_event;
    uint32_t watchdog_diagnostic_token;
    uint32_t watchdog_diagnostic_generation;
    uint32_t watchdog_diagnostic_retry_after_ms;
    uint8_t watchdog_diagnostic_retries;
    int watchdog_diagnostic_last_error;

    /*
     * 故障闭环状态。一次 incident 最多保留每个逻辑轴一个首发故障，
     * 事件槽位同时容纳 FAULT 和 STOP_FAILURE；所有持久化请求仍经
     * diagnostics_worker，故障状态本身不会触发直接 Flash 访问。
     */
    bool fault_incident_active;
    bool fault_stop_attempted;
    bool fault_events_ready;
    uint8_t fault_axis_mask;
    uint8_t fault_stop_retry_mask;
    uint8_t fault_stop_attempts[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
    uint32_t fault_latched_codes[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
    uint32_t fault_codes[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
    int fault_stop_results[HOST_DISPATCH_LOGICAL_AXIS_COUNT];
    uint32_t fault_stop_retry_after_ms;
    uint32_t fault_generation;
    struct host_service_diagnostic_event_slot fault_event_slots[
        HOST_SERVICE_FAULT_EVENT_CAPACITY];

    bool valid_heartbeat_seen;
    int last_error;
};

/* 使用协议固定的 500 ms 状态周期和 500 ms 看门狗租约初始化服务。 */
int host_service_init(
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_motor_job_port *job_port,
    uint32_t now_ms);

/*
 * 演示/台架模式：让固件自己维持心跳租约，通信看门狗不再锁存，
 * 因此也不会因“500 ms 没收到心跳”而下发内部 STOP_ALL 打断本地动作。
 * 生产模式不要调用（保持默认 false，行为与原先一致）。
 */
void host_service_set_watchdog_keepalive(struct host_service *service,
                                        bool enabled);

/* Attach optional auxiliary GPIO and persistent diagnostic adapters. */
int host_service_attach_storage_worker(struct host_service *service, struct diagnostics_worker *worker, bool require_motion_storage);
int host_service_attach_dc_motor(struct host_service *service,
                                  struct dc_motor *dc);
int host_service_attach_aux_io(struct host_service *service,
                               struct aux_io *io);
int host_service_attach_diagnostics(struct host_service *service,
                                    struct diagnostics *diagnostics);
int host_service_set_task_health(struct host_service *service,
                                 uint32_t task_health);
int host_service_freeze_prefault(struct host_service *service);
int host_service_read_prefault_snapshot(
    const struct host_service *service,
    struct diagnostics_prefault_sample *out,
    size_t capacity,
    size_t *out_count);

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

/* 第二条主机链路（USART2）的字节流入口；语义与上面两个一致。 */
int host_service_feed_rx2(
    struct host_service *service,
    const uint8_t *data,
    size_t length);
int host_service_feed_rx_at2(
    struct host_service *service,
    const uint8_t *data,
    size_t length,
    uint32_t received_at_ms);

/*
 * 在任务上下文中处理最多 HOST_SERVICE_RX_EVENT_BUDGET 个 RX event，并在
 * 到期时生成四逻辑轴状态上报。HEARTBEAT 不生成响应；普通响应进入高优先级
 * 发送队列或有界 pending FIFO，状态帧进入低优先级状态队列。函数不会等待
 * UART，也不会直接从 ISR 调用电机接口。
 */
int host_service_process(struct host_service *service, uint32_t now_ms);

/* 立即生成一次轴 1、2、3、4 的 type=0x82 状态帧。 */
int host_service_publish_status(
    struct host_service *service,
    uint32_t now_ms);

/* 取出一帧完整、已编码的发送数据；返回值沿用 host_transport。 */
int host_service_pop_tx_bytes(
    struct host_service *service,
    uint8_t *buffer,
    size_t capacity,
    size_t *length);

/* 取出第二条主机链路（USART2）的一帧完整发送数据。 */
int host_service_pop_tx_bytes2(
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
