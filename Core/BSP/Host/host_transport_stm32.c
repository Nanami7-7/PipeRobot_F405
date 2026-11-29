#include "host_transport_stm32.h"
#include "bsp_rs485_stm32.h"

#include <string.h>

/* USART1/USART2 的 HAL 回调没有用户上下文；这里按 UART 实例各维护一个
 * 活动适配器槽位，支持两条主机链路（USART1 + USART2）。 */
static struct host_transport_stm32 *s_adapter_usart1;
static struct host_transport_stm32 *s_adapter_usart2;

static struct host_transport_stm32 *adapter_for_uart(UART_HandleTypeDef *uart)
{
    if (uart == NULL) {
        return NULL;
    }
    if (uart->Instance == USART1) {
        return s_adapter_usart1;
    }
    if (uart->Instance == USART2) {
        return s_adapter_usart2;
    }
    return NULL;
}

/* pump_tx 与 HAL 错误回调可能在任务/中断上下文交错执行。 */
static uint32_t enter_irq_critical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void leave_irq_critical(uint32_t primask)
{
    if (primask == 0U) {
        __enable_irq();
    }
}

static uint8_t rx_next(uint8_t index)
{
    ++index;
    if (index >= HOST_TRANSPORT_STM32_RX_CHUNK_CAPACITY) {
        index = 0U;
    }
    return index;
}

static int adapter_is_ready(const struct host_transport_stm32 *adapter)
{
    if (adapter == NULL || adapter->initialized == 0U ||
        adapter->uart == NULL || adapter->transport == NULL) {
        return 0;
    }
    return 1;
}

static void clear_uart_error_flags(UART_HandleTypeDef *uart)
{
    if (uart == NULL) {
        return;
    }

    __HAL_UART_CLEAR_PEFLAG(uart);
    __HAL_UART_CLEAR_FEFLAG(uart);
    __HAL_UART_CLEAR_NEFLAG(uart);
    __HAL_UART_CLEAR_OREFLAG(uart);
    __HAL_UART_CLEAR_IDLEFLAG(uart);
}

/*
 * UART 错误可能由 HAL 的中断回调报告。这里仅在任务上下文调用：
 * 停止 DMA、清除错误标志并丢弃无法确认完整性的活动 TX 帧。
 * 不能把这些操作放回 HAL_UART_ErrorCallback()，否则会在 ISR 中执行
 * 较重的 HAL/DMA 操作，且可能与任务中的 pump_tx 竞争 UART 状态。
 */
static int prepare_uart_recovery(
    struct host_transport_stm32 *adapter)
{
    HAL_StatusTypeDef status;

    if (!adapter_is_ready(adapter)) {
        return HOST_TRANSPORT_STM32_ERR_NOT_INITIALIZED;
    }

    /* 先消费当前恢复请求；恢复期间若再次报错，ISR 会重新置位它。 */
    adapter->uart_recovery_pending = 0U;
    status = HAL_UART_DMAStop(adapter->uart);
    clear_uart_error_flags(adapter->uart);

    /* 错误发生时无法确认帧边界，活动或待启动帧均不得重放。 */
    if (adapter->tx_active != 0U || adapter->tx_pending != 0U) {
        adapter->tx_active = 0U;
        adapter->tx_pending = 0U;
        adapter->tx_dma_length = 0U;
        ++adapter->tx_aborted_count;
    }

    adapter->rx_restart_pending = 1U;
    if (status != HAL_OK) {
        return HOST_TRANSPORT_STM32_ERR_UART;
    }
    return HOST_TRANSPORT_STM32_OK;
}

int host_transport_stm32_init(struct host_transport_stm32 *adapter,
                              UART_HandleTypeDef *uart,
                              struct host_transport *transport)
{
    struct host_transport_stm32 **slot;

    if (adapter == NULL || uart == NULL || transport == NULL ||
        transport->initialized == 0U ||
        (uart->Instance != USART1 && uart->Instance != USART2)) {
        return HOST_TRANSPORT_STM32_ERR_INVALID_ARGUMENT;
    }
    slot = (uart->Instance == USART1) ? &s_adapter_usart1 : &s_adapter_usart2;
    if (adapter->initialized != 0U || *slot != NULL) {
        /* 活动适配器不能通过 memset 覆盖；必须先完整 deinit。 */
        return HOST_TRANSPORT_STM32_ERR_ALREADY_BOUND;
    }
    if (uart->hdmarx == NULL || uart->hdmatx == NULL ||
        uart->hdmarx->Parent != uart || uart->hdmatx->Parent != uart) {
        return HOST_TRANSPORT_STM32_ERR_NO_DMA;
    }
    if (uart->hdmarx->Init.Mode != DMA_NORMAL ||
        uart->hdmatx->Init.Mode != DMA_NORMAL) {
        return HOST_TRANSPORT_STM32_ERR_UART;
    }

    memset(adapter, 0, sizeof(*adapter));
    adapter->uart = uart;
    adapter->transport = transport;
    adapter->initialized = 1U;
    *slot = adapter;
    return HOST_TRANSPORT_STM32_OK;
}

int host_transport_stm32_deinit(struct host_transport_stm32 *adapter)
{
    UART_HandleTypeDef *uart;

    if (!adapter_is_ready(adapter)) {
        return HOST_TRANSPORT_STM32_ERR_NOT_INITIALIZED;
    }

    uart = adapter->uart;
    /* 先解除回调路由并标记为非活动，再停止 DMA，避免回调访问清理中的对象。 */
    if (s_adapter_usart1 == adapter) {
        s_adapter_usart1 = NULL;
    } else if (s_adapter_usart2 == adapter) {
        s_adapter_usart2 = NULL;
    }
    adapter->initialized = 0U;
    __DMB();
    (void)HAL_UART_DMAStop(uart);
    clear_uart_error_flags(uart);
    adapter->tx_active = 0U;
    adapter->tx_pending = 0U;
    adapter->rx_restart_pending = 0U;
    adapter->uart_recovery_pending = 0U;
    return HOST_TRANSPORT_STM32_OK;
}

int host_transport_stm32_start_rx(struct host_transport_stm32 *adapter)
{
    HAL_StatusTypeDef status;

    if (!adapter_is_ready(adapter)) {
        return HOST_TRANSPORT_STM32_ERR_NOT_INITIALIZED;
    }
    if (adapter->uart->hdmarx == NULL || adapter->uart->hdmarx->Parent != adapter->uart) {
        return HOST_TRANSPORT_STM32_ERR_NO_DMA;
    }
    if (adapter->uart->hdmarx->Init.Mode != DMA_NORMAL) {
        return HOST_TRANSPORT_STM32_ERR_UART;
    }

    status = HAL_UARTEx_ReceiveToIdle_DMA(
        adapter->uart,
        adapter->rx_dma_buffer,
        (uint16_t)sizeof(adapter->rx_dma_buffer));
    if (status != HAL_OK) {
        return status == HAL_BUSY ? HOST_TRANSPORT_STM32_ERR_RX_BUSY
                                  : HOST_TRANSPORT_STM32_ERR_UART;
    }

    /* 只在 IDLE 或 DMA 完成时交接，避免半传输事件制造重复数据块。 */
    __HAL_DMA_DISABLE_IT(adapter->uart->hdmarx, DMA_IT_HT);
    adapter->rx_restart_pending = 0U;
    return HOST_TRANSPORT_STM32_OK;
}

void host_transport_stm32_on_rx_event(
    struct host_transport_stm32 *adapter,
    uint16_t size,
    HAL_UART_RxEventTypeTypeDef event_type)
{
    uint8_t head;
    uint8_t next;
    struct host_transport_stm32_rx_chunk *chunk;
    int restart_result;

    if (!adapter_is_ready(adapter)) {
        return;
    }

    if (event_type != HAL_UART_RXEVENT_IDLE &&
        event_type != HAL_UART_RXEVENT_TC) {
        /* HT 事件不结束 Normal DMA 接收，不能把它当成完整数据块。 */
        return;
    }

    if (size > sizeof(adapter->rx_dma_buffer)) {
        size = (uint16_t)sizeof(adapter->rx_dma_buffer);
    }

    head = adapter->rx_head;
    next = rx_next(head);
    if (size != 0U) {
        if (next == adapter->rx_tail) {
            ++adapter->rx_dropped_chunks;
            adapter->rx_overflow_pending = 1U;
        } else {
            chunk = &adapter->rx_chunks[head];
            memcpy(chunk->data, adapter->rx_dma_buffer, size);
            chunk->length = size;
            chunk->received_at_ms = HAL_GetTick();
            chunk->timestamp_valid = 1U;
            __DMB();
            adapter->rx_head = next;
        }
    }

    /* 回调完成后立即重新接收，业务解析留给任务上下文。 */
    restart_result = host_transport_stm32_start_rx(adapter);
    adapter->last_rx_error = restart_result;
    if (restart_result != HOST_TRANSPORT_STM32_OK) {
        adapter->rx_restart_pending = 1U;
    }
}

int host_transport_stm32_process_rx(struct host_transport_stm32 *adapter)
{
    int first_error = HOST_TRANSPORT_STM32_OK;
    uint32_t dropped_before;
    int restart_result;

    if (!adapter_is_ready(adapter)) {
        return HOST_TRANSPORT_STM32_ERR_NOT_INITIALIZED;
    }

    if (adapter->uart_recovery_pending != 0U) {
        restart_result = prepare_uart_recovery(adapter);
        adapter->last_rx_error = restart_result;
        if (restart_result != HOST_TRANSPORT_STM32_OK &&
            first_error == HOST_TRANSPORT_STM32_OK) {
            first_error = restart_result;
        }
    }

    if (adapter->rx_restart_pending != 0U) {
        restart_result = host_transport_stm32_start_rx(adapter);
        adapter->last_rx_error = restart_result;
        if (restart_result != HOST_TRANSPORT_STM32_OK &&
            first_error == HOST_TRANSPORT_STM32_OK) {
            first_error = restart_result;
        }
    }

    dropped_before = adapter->rx_dropped_chunks;
    for (;;) {
        uint8_t tail;
        uint8_t head;
        struct host_transport_stm32_rx_chunk *chunk;
        int ret;

        __DMB();
        tail = adapter->rx_tail;
        head = adapter->rx_head;
        if (tail == head) {
            break;
        }

        chunk = &adapter->rx_chunks[tail];
        ret = chunk->timestamp_valid != 0U
                  ? host_transport_feed_rx_at(adapter->transport,
                                              chunk->data,
                                              chunk->length,
                                              chunk->received_at_ms)
                  : host_transport_feed_rx(adapter->transport,
                                           chunk->data,
                                           chunk->length);
        if (ret != HOST_TRANSPORT_OK && first_error == HOST_TRANSPORT_STM32_OK) {
            first_error = ret;
        }
        adapter->last_rx_error = ret;
        __DMB();
        adapter->rx_tail = rx_next(tail);
    }

    if ((adapter->rx_overflow_pending != 0U ||
         adapter->rx_dropped_chunks != dropped_before) &&
        first_error == HOST_TRANSPORT_STM32_OK) {
        adapter->rx_overflow_pending = 0U;
        first_error = HOST_TRANSPORT_STM32_ERR_RX_QUEUE_FULL;
    }
    return first_error;
}

int host_transport_stm32_pump_tx(struct host_transport_stm32 *adapter)
{
    int ret;
    size_t length = 0U;
    enum host_transport_tx_priority priority;
    HAL_StatusTypeDef status;
    uint32_t primask;

    if (!adapter_is_ready(adapter)) {
        return HOST_TRANSPORT_STM32_ERR_NOT_INITIALIZED;
    }

    primask = enter_irq_critical();
    if (adapter->tx_active != 0U || adapter->tx_pending != 0U) {
        leave_irq_critical(primask);
        return HOST_TRANSPORT_STM32_ERR_TX_BUSY;
    }

    /* 先查看但不出队；只有 DMA 真正接受后才提交队首帧。这样 HAL_BUSY
     * 时诊断分片仍留在专用队列，服务层不会误认为它已经离开适配层。 */
    ret = host_transport_peek_tx_bytes(
        adapter->transport,
        adapter->tx_dma_buffer,
        sizeof(adapter->tx_dma_buffer),
        &length,
        &priority);
    if (ret == HOST_TRANSPORT_ERR_TX_EMPTY) {
        leave_irq_critical(primask);
        return HOST_TRANSPORT_STM32_OK;
    }
    if (ret != HOST_TRANSPORT_OK) {
        leave_irq_critical(primask);
        return ret;
    }
    if (length == 0U || length > UINT16_MAX) {
        leave_irq_critical(primask);
        return HOST_TRANSPORT_STM32_ERR_UART;
    }

    if (adapter->uart->hdmatx == NULL ||
        adapter->uart->hdmatx->Parent != adapter->uart ||
        adapter->uart->hdmatx->Init.Mode != DMA_NORMAL) {
        leave_irq_critical(primask);
        return HOST_TRANSPORT_STM32_ERR_NO_DMA;
    }

    adapter->tx_dma_length = (uint16_t)length;
    adapter->tx_pending = 1U;
    adapter->tx_pending_priority = (uint8_t)priority;
    adapter->tx_active = 1U;
    status = HAL_UART_Transmit_DMA(adapter->uart,
                                   adapter->tx_dma_buffer,
                                   adapter->tx_dma_length);
    if (status == HAL_OK) {
        ret = host_transport_commit_tx_frame(adapter->transport);
        if (ret != HOST_TRANSPORT_OK) {
            /* DMA 已经启动而队列提交失败只能记录为适配器错误；不重复
             * 调用 DMA，等待完成回调后由上层记录该异常。 */
            adapter->tx_active = 0U;
            adapter->tx_pending = 0U;
            leave_irq_critical(primask);
            return HOST_TRANSPORT_STM32_ERR_UART;
        }
        adapter->tx_pending = 0U;
        leave_irq_critical(primask);
        return HOST_TRANSPORT_STM32_OK;
    }

    /* HAL_BUSY/错误时队首帧尚未提交，下一次 pump 可以安全重试；这也
     * 避免诊断分片在 UART 忙时被重复排队或被误当作状态帧丢弃。 */
    adapter->tx_active = 0U;
    adapter->tx_pending = 0U;
    leave_irq_critical(primask);
    return status == HAL_BUSY ? HOST_TRANSPORT_STM32_ERR_TX_BUSY
                              : HOST_TRANSPORT_STM32_ERR_UART;
}

bool host_transport_stm32_is_tx_busy(
    const struct host_transport_stm32 *adapter)
{
    return adapter != NULL &&
           (adapter->tx_active != 0U || adapter->tx_pending != 0U);
}

void host_transport_stm32_on_tx_complete(
    struct host_transport_stm32 *adapter)
{
    if (adapter_is_ready(adapter)) {
        adapter->tx_active = 0U;
    }
}

void host_transport_stm32_on_uart_error(
    struct host_transport_stm32 *adapter)
{
    if (!adapter_is_ready(adapter)) {
        return;
    }

    ++adapter->uart_error_count;
    /*
     * HAL 错误回调可能运行在 ISR 中。这里只记录事件，不能停止 DMA、
     * 清除 UART 标志、重启接收或操作发送队列；这些动作由
     * host_transport_stm32_process_rx() 在任务上下文完成。
     */
    adapter->uart_recovery_pending = 1U;
    adapter->rx_restart_pending = 1U;
}

/* HAL 弱回调的唯一工程实现；按 UART 实例路由到对应传输层。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    struct host_transport_stm32 *adapter;

    if (huart != NULL && huart->Instance == UART5) {
        BSP_Rs485_OnRxEvent(huart, Size, HAL_UARTEx_GetRxEventType(huart));
        return;
    }

    adapter = adapter_for_uart(huart);
    if (adapter == NULL) {
        return;
    }

    host_transport_stm32_on_rx_event(
        adapter,
        Size,
        HAL_UARTEx_GetRxEventType(huart));
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    struct host_transport_stm32 *adapter = adapter_for_uart(huart);

    if (adapter != NULL) {
        host_transport_stm32_on_tx_complete(adapter);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    struct host_transport_stm32 *adapter;

    if (huart != NULL && huart->Instance == UART5) {
        BSP_Rs485_OnUartError(huart);
        return;
    }

    adapter = adapter_for_uart(huart);
    if (adapter != NULL) {
        host_transport_stm32_on_uart_error(adapter);
    }
}
