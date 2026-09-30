/**
 * @file    bsp_rs485.c
 * @brief   USART3 + 自动收发 TTL-RS485 驱动
 *
 * USART3 RX 采用循环 DMA。中断回调只记录 DMA 游标/错误并释放信号量，
 * 数据复制、环形缓冲处理、错误恢复和 DMA 重启均在任务上下文完成。
 */
#include "bsp_rs485_conf.h"
#include "bsp_rs485.h"
#include "bsp_rs485_stm32.h"
#include "rs485_rx_ring.h"

#include "main.h"
#include "cmsis_os2.h"

#include <stdbool.h>
#include <string.h>

static osMutexId_t s_bus_mutex;
static osSemaphoreId_t s_rx_signal;
static volatile bool s_initialized;
static volatile bool s_faulted;

static uint8_t s_dma_rx_buffer[BSP_RS485_RX_DMA_BUFFER_SIZE];
static uint8_t s_rx_ring_storage[BSP_RS485_RX_RING_SIZE];
static struct rs485_rx_ring s_rx_ring;

/* 以下字段由 HAL 回调写入，由接收任务读取。 */
static volatile uint16_t s_dma_event_position;
static volatile uint32_t s_dma_event_count;
static volatile uint32_t s_dma_tc_count;
static volatile bool s_rx_event_pending;
static volatile bool s_rx_error_pending;
static volatile uint32_t s_rx_error_count;

/* 以下字段只由任务上下文维护。 */
static uint16_t s_processed_position;
static uint32_t s_processed_event_count;
static uint32_t s_processed_tc_count;

/*
 * 串口初始化只在系统启动阶段执行；运行期间的收发操作必须先持有这把锁。
 * 不能在锁不存在时继续访问 UART，否则会掩盖“未初始化”的真实错误。
 */
static uint32_t rs485_ms_to_ticks(uint32_t timeout_ms)
{
    uint32_t frequency = osKernelGetTickFreq();
    uint64_t ticks;

    if (timeout_ms == osWaitForever || frequency == 0U) {
        return timeout_ms;
    }
    ticks = ((uint64_t)timeout_ms * frequency + 999U) / 1000U;
    if (ticks == 0U && timeout_ms != 0U) {
        ticks = 1U;
    }
    return ticks > UINT32_MAX ? UINT32_MAX : (uint32_t)ticks;
}

static osStatus_t rs485_lock_for_ms(uint32_t timeout_ms)
{
    if (s_bus_mutex == NULL) {
        return osErrorParameter;
    }
    if (osKernelGetState() != osKernelRunning) {
        return osMutexAcquire(s_bus_mutex, osWaitForever);
    }
    return osMutexAcquire(s_bus_mutex, rs485_ms_to_ticks(timeout_ms));
}

static int rs485_lock(void)
{
    return rs485_lock_for_ms(osWaitForever) == osOK
               ? BSP_RS485_OK
               : BSP_RS485_ERR_MUTEX;
}

static void rs485_unlock(void)
{
    if (s_bus_mutex != NULL) {
        (void)osMutexRelease(s_bus_mutex);
    }
}

/* 当前板级自动收发转换器固定按 19200 8N1 使用，其他格式必须显式拒绝。 */
static bool rs485_format_supported(uint32_t baudrate, char parity,
                                   uint8_t data_bits, uint8_t stop_bits)
{
    return baudrate == BSP_RS485_MODBUS_BAUD &&
           parity == BSP_RS485_MODBUS_PARITY &&
           data_bits == BSP_RS485_MODBUS_DATA_BITS &&
           stop_bits == BSP_RS485_MODBUS_STOP_BITS;
}

/* 判断 CubeMX 已经写入的 HAL 配置是否与 Modbus 端点配置一致。 */
static bool rs485_uart_config_matches(uint32_t baudrate)
{
    return BSP_RS485_UART_HANDLE.Instance == USART3 &&
           BSP_RS485_UART_HANDLE.Init.BaudRate == baudrate &&
           BSP_RS485_UART_HANDLE.Init.WordLength == UART_WORDLENGTH_8B &&
           BSP_RS485_UART_HANDLE.Init.StopBits == UART_STOPBITS_1 &&
           BSP_RS485_UART_HANDLE.Init.Parity == UART_PARITY_NONE &&
           BSP_RS485_UART_HANDLE.Init.Mode == UART_MODE_TX_RX &&
           BSP_RS485_UART_HANDLE.Init.HwFlowCtl == UART_HWCONTROL_NONE &&
           BSP_RS485_UART_HANDLE.Init.OverSampling == UART_OVERSAMPLING_16;
}

static bool rs485_uart_is_initialized(void)
{
    return BSP_RS485_UART_HANDLE.Instance == USART3 &&
           BSP_RS485_UART_HANDLE.gState != HAL_UART_STATE_RESET &&
           BSP_RS485_UART_HANDLE.RxState != HAL_UART_STATE_RESET;
}

static bool rs485_dma_is_configured(void)
{
    DMA_HandleTypeDef *dma = BSP_RS485_UART_HANDLE.hdmarx;

    return BSP_RS485_UART_HANDLE.Instance == USART3 &&
           dma != NULL && dma->Instance != NULL;
}

static bool rs485_uart_resources_present(void)
{
    return rs485_uart_is_initialized() || rs485_dma_is_configured();
}

static bool rs485_dma_is_running(void)
{
    DMA_HandleTypeDef *dma = BSP_RS485_UART_HANDLE.hdmarx;

    return rs485_dma_is_configured() &&
           HAL_IS_BIT_SET(BSP_RS485_UART_HANDLE.Instance->CR3,
                          USART_CR3_DMAR) &&
           HAL_IS_BIT_SET(dma->Instance->CR, DMA_SxCR_EN);
}

/* 将固定的 19200 8N1 配置真正写入 HAL，而不是只在上层保存参数。 */
static int rs485_apply_uart_config(uint32_t baudrate)
{
    if (rs485_uart_is_initialized() &&
        HAL_UART_DeInit(&BSP_RS485_UART_HANDLE) != HAL_OK) {
        return BSP_RS485_ERR_UART;
    }

    BSP_RS485_UART_HANDLE.Init.BaudRate = baudrate;
    BSP_RS485_UART_HANDLE.Init.WordLength = UART_WORDLENGTH_8B;
    BSP_RS485_UART_HANDLE.Init.StopBits = UART_STOPBITS_1;
    BSP_RS485_UART_HANDLE.Init.Parity = UART_PARITY_NONE;
    BSP_RS485_UART_HANDLE.Init.Mode = UART_MODE_TX_RX;
    BSP_RS485_UART_HANDLE.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    BSP_RS485_UART_HANDLE.Init.OverSampling = UART_OVERSAMPLING_16;

    return HAL_UART_Init(&BSP_RS485_UART_HANDLE) == HAL_OK
               ? BSP_RS485_OK
               : BSP_RS485_ERR_UART;
}

static uint16_t rs485_dma_position(void)
{
    DMA_HandleTypeDef *dma = BSP_RS485_UART_HANDLE.hdmarx;
    uint32_t remaining;

    if (dma == NULL) {
        return 0U;
    }

    remaining = __HAL_DMA_GET_COUNTER(dma);
    if (remaining > BSP_RS485_RX_DMA_BUFFER_SIZE) {
        remaining = BSP_RS485_RX_DMA_BUFFER_SIZE;
    }
    return (uint16_t)((BSP_RS485_RX_DMA_BUFFER_SIZE - remaining) %
                      BSP_RS485_RX_DMA_BUFFER_SIZE);
}

static void rs485_drain_signal(void)
{
    if (s_rx_signal == NULL) {
        return;
    }
    while (osSemaphoreAcquire(s_rx_signal, 0U) == osOK) {
        /* 清理旧事件；DMA 当前游标由任务重新采样。 */
    }
}

static void rs485_reset_dma_tracking(void)
{
    s_dma_event_position = 0U;
    s_dma_event_count = 0U;
    s_dma_tc_count = 0U;
    s_rx_event_pending = false;
    s_rx_error_pending = false;
    s_processed_position = 0U;
    s_processed_event_count = 0U;
    s_processed_tc_count = 0U;
    rs485_drain_signal();
}

static int rs485_start_dma_locked(void)
{
    HAL_StatusTypeDef status;

    if (BSP_RS485_UART_HANDLE.hdmarx == NULL) {
        return BSP_RS485_ERR_UART;
    }

    /*
     * 追踪基线已经在启动前清零。启动后不能把当前 DMA 游标当成
     * “已消费位置”，否则设备在 HAL 启动与本函数返回之间发来的
     * 响应前缀会被静默丢弃。
     */
    status = HAL_UARTEx_ReceiveToIdle_DMA(&BSP_RS485_UART_HANDLE,
                                          s_dma_rx_buffer,
                                          BSP_RS485_RX_DMA_BUFFER_SIZE);
    if (status != HAL_OK || !rs485_dma_is_running()) {
        return BSP_RS485_ERR_UART;
    }

    /* HAL 在循环模式下保持 DMA 接收；HT/TC/IDLE 均通过统一回调报告。 */
    return BSP_RS485_OK;
}

/* HAL_UART_DMAStop() 会忽略 HAL_DMA_Abort() 的返回值，因此额外确认硬件位。 */
static int rs485_stop_dma_locked(void)
{
    DMA_HandleTypeDef *dma = BSP_RS485_UART_HANDLE.hdmarx;
    HAL_StatusTypeDef uart_status;
    uint32_t start;

    /*
     * 初始化失败回滚时，DMA 可能尚未由 HAL 配置完成。此时只要 DMAR
     * 没有打开，就没有需要停止的接收资源，必须允许继续释放互斥锁和信号量。
     */
    if (BSP_RS485_UART_HANDLE.Instance != USART3) {
        return BSP_RS485_ERR_UART;
    }
    if (!rs485_dma_is_configured()) {
        return HAL_IS_BIT_SET(BSP_RS485_UART_HANDLE.Instance->CR3,
                              USART_CR3_DMAR)
                   ? BSP_RS485_ERR_UART
                   : BSP_RS485_OK;
    }

    uart_status = HAL_UART_DMAStop(&BSP_RS485_UART_HANDLE);
    ATOMIC_CLEAR_BIT(BSP_RS485_UART_HANDLE.Instance->CR3, USART_CR3_DMAR);

    if (HAL_IS_BIT_SET(dma->Instance->CR, DMA_SxCR_EN)) {
        /* 作为 HAL 异常路径的兜底，防止旧 DMA 继续写入接收缓冲区。 */
        __HAL_DMA_DISABLE(dma);
        start = HAL_GetTick();
        while (HAL_IS_BIT_SET(dma->Instance->CR, DMA_SxCR_EN)) {
            if ((HAL_GetTick() - start) > BSP_RS485_DMA_STOP_TIMEOUT_MS) {
                return BSP_RS485_ERR_UART;
            }
        }
    }

    if (HAL_IS_BIT_SET(BSP_RS485_UART_HANDLE.Instance->CR3, USART_CR3_DMAR) ||
        HAL_IS_BIT_SET(dma->Instance->CR, DMA_SxCR_EN) ||
        uart_status != HAL_OK) {
        return BSP_RS485_ERR_UART;
    }
    return BSP_RS485_OK;
}

static void rs485_clear_uart_errors(void)
{
    __HAL_UART_CLEAR_PEFLAG(&BSP_RS485_UART_HANDLE);
    __HAL_UART_CLEAR_FEFLAG(&BSP_RS485_UART_HANDLE);
    __HAL_UART_CLEAR_NEFLAG(&BSP_RS485_UART_HANDLE);
    __HAL_UART_CLEAR_OREFLAG(&BSP_RS485_UART_HANDLE);
    __HAL_UART_CLEAR_IDLEFLAG(&BSP_RS485_UART_HANDLE);
}

/* 必须在任务上下文调用；不会从 UART/DMA ISR 中重启 DMA。 */
static int rs485_restart_rx_locked(void)
{
    int ret;

    ret = rs485_stop_dma_locked();
    if (ret != BSP_RS485_OK) {
        s_faulted = true;
        s_initialized = false;
        return ret;
    }

    rs485_clear_uart_errors();
    rs485_rx_ring_flush(&s_rx_ring);
    rs485_reset_dma_tracking();

    ret = rs485_start_dma_locked();
    if (ret != BSP_RS485_OK) {
        s_faulted = true;
        s_initialized = false;
        return ret;
    }
    s_faulted = false;
    return BSP_RS485_OK;
}

static int rs485_copy_dma_range(uint16_t from, uint16_t to,
                                 uint32_t wrap_count)
{
    size_t first;
    size_t second;
    size_t length;

    if (from >= BSP_RS485_RX_DMA_BUFFER_SIZE ||
        to >= BSP_RS485_RX_DMA_BUFFER_SIZE || wrap_count > 1U) {
        return -1;
    }

    /* 没有发生回绕时，游标只能向前移动。 */
    if (wrap_count == 0U) {
        if (to < from) {
            return -1;
        }
        return rs485_rx_ring_push(&s_rx_ring, &s_dma_rx_buffer[from],
                                  (size_t)(to - from));
    }

    /*
     * 已知恰好发生一次 TC 回绕时，即使 to >= from 也必须按跨界区间
     * 处理；这覆盖了“回绕后又写入新数据”和“整整一圈回到原点”两种情况。
     * 因而 from == to 且 wrap_count == 1 表示完整 DMA 缓冲区，而不是无数据。
     */
    first = BSP_RS485_RX_DMA_BUFFER_SIZE - from;
    second = to;
    length = first + second;

    /*
     * 先验证整个跨界区间能够一次性放入软件环形缓冲，再执行两次 push。
     * 否则第一段成功、第二段失败会留下半帧，污染下一笔 Modbus 事务。
     */
    if (length > s_rx_ring.capacity - s_rx_ring.count) {
        s_rx_ring.overflow = true;
        return -1;
    }
    if (first > 0U &&
        rs485_rx_ring_push(&s_rx_ring, &s_dma_rx_buffer[from], first) != 0) {
        return -1;
    }
    return second == 0U
               ? 0
               : rs485_rx_ring_push(&s_rx_ring, s_dma_rx_buffer, second);
}

/* 在任务上下文根据 DMA 当前游标把新增数据放入软件环形缓冲。 */
static int rs485_process_dma_locked(void)
{
    uint16_t current;
    uint32_t event_count;
    uint32_t tc_count;
    uint32_t tc_delta;
    uint16_t event_position;

    if (!s_initialized) {
        return BSP_RS485_ERR_NOT_INITIALIZED;
    }
    if (!rs485_dma_is_running()) {
        return BSP_RS485_ERR_UART;
    }
    if (s_rx_error_pending) {
        return BSP_RS485_ERR_UART;
    }

    /*
     * TC 计数和 DMA 游标必须来自同一个稳定快照。若任务读取游标期间
     * 发生新的 TC，则重试，避免用旧的回绕次数解释新的游标。
     */
    do {
        tc_count = s_dma_tc_count;
        current = rs485_dma_position();
        event_count = s_dma_event_count;
    } while (tc_count != s_dma_tc_count);
    event_position = s_dma_event_position;
    tc_delta = tc_count - s_processed_tc_count;

    if (event_position >= BSP_RS485_RX_DMA_BUFFER_SIZE ||
        tc_delta > 1U ||
        (tc_delta == 0U && current < s_processed_position)) {
        return BSP_RS485_ERR_UART;
    }

    /*
     * 发生一次 TC 后，如果游标已经越过旧起点，DMA 已经覆盖了旧缓冲区
     * 的前缀；旧区间无法恢复，继续交付会把两笔事务拼成脏帧，必须报 I/O
     * 错误并由上层事务触发 Flush/重启。current == processed_position
     * 表示恰好完整覆盖一圈，仍可安全复制整个 DMA 缓冲区。
     */
    if (tc_delta == 1U && current > s_processed_position) {
        return BSP_RS485_ERR_UART;
    }

    if (rs485_copy_dma_range(s_processed_position, current, tc_delta) != 0) {
        return BSP_RS485_ERR_UART;
    }

    s_processed_position = current;
    s_processed_event_count = event_count;
    s_processed_tc_count = tc_count;
    s_rx_event_pending = (event_count != s_dma_event_count);
    return BSP_RS485_OK;
}

int BSP_Rs485_Init(uint32_t baudrate, char parity,
                   uint8_t data_bits, uint8_t stop_bits)
{
    bool created_mutex = false;
    int ret;

    /* 自动收发芯片根据 UART TX 活动切换方向，不操作 DE/RE GPIO。 */
    if (!rs485_format_supported(baudrate, parity, data_bits, stop_bits)) {
        return BSP_RS485_ERR_INVALID;
    }

    /* osMutexNew/osSemaphoreNew 只能在内核初始化后调用。 */
    if (s_bus_mutex == NULL) {
        s_bus_mutex = osMutexNew(NULL);
        if (s_bus_mutex == NULL) {
            return BSP_RS485_ERR_MUTEX;
        }
        created_mutex = true;
    }
    if (s_rx_signal == NULL) {
        s_rx_signal = osSemaphoreNew(1U, 0U, NULL);
        if (s_rx_signal == NULL) {
            if (created_mutex) {
                (void)osMutexDelete(s_bus_mutex);
                s_bus_mutex = NULL;
            }
            return BSP_RS485_ERR_MUTEX;
        }
    }
    if (s_initialized) {
        /* libmodbus 再次 Init 时不能清空正在接收的有效事务数据。 */
        if (!rs485_uart_config_matches(baudrate) || s_faulted ||
            !rs485_uart_is_initialized() || !rs485_dma_is_running()) {
            s_faulted = true;
            return BSP_RS485_ERR_UART;
        }
        return BSP_RS485_OK;
    }

    /* CubeMX 通常已经完成一次初始化；配置一致时不重复 DeInit/Init。 */
    if (!rs485_uart_is_initialized() ||
        !rs485_uart_config_matches(baudrate)) {
        ret = rs485_apply_uart_config(baudrate);
        if (ret != BSP_RS485_OK) {
            return ret;
        }
    }

    memset(s_dma_rx_buffer, 0, sizeof(s_dma_rx_buffer));
    rs485_rx_ring_init(&s_rx_ring, s_rx_ring_storage,
                       sizeof(s_rx_ring_storage));
    rs485_reset_dma_tracking();
    rs485_clear_uart_errors();
    s_faulted = false;
    s_initialized = true;
    ret = rs485_start_dma_locked();
    if (ret != BSP_RS485_OK) {
        s_initialized = false;
        s_faulted = true;
        (void)rs485_stop_dma_locked();
        return ret;
    }
    return BSP_RS485_OK;
}

int BSP_Rs485_DeInit(void)
{
    int ret;
    int stop_ret;
    int uart_ret;

    if (s_bus_mutex == NULL) {
        return BSP_RS485_ERR_NOT_INITIALIZED;
    }
    if (rs485_lock() != BSP_RS485_OK) {
        return BSP_RS485_ERR_MUTEX;
    }

    /* 标记为不可用后，晚到的 DMA/USART 回调只会被忽略。 */
    s_initialized = false;
    stop_ret = rs485_stop_dma_locked();
    if (stop_ret != BSP_RS485_OK) {
        s_faulted = true;
        rs485_unlock();
        return stop_ret;
    }

    /* 只在 UART/DMA 确实完成过初始化时调用 HAL_DeInit，避免部分失败路径
     * 触发 HAL_DMA_DeInit 对空 DMA 句柄的访问。 */
    if (rs485_uart_resources_present()) {
        rs485_clear_uart_errors();
    }
    rs485_rx_ring_flush(&s_rx_ring);
    rs485_reset_dma_tracking();
    if (rs485_uart_resources_present()) {
        uart_ret = HAL_UART_DeInit(&BSP_RS485_UART_HANDLE) == HAL_OK
                       ? BSP_RS485_OK
                       : BSP_RS485_ERR_UART;
        if (uart_ret != BSP_RS485_OK) {
            s_faulted = true;
            rs485_unlock();
            return uart_ret;
        }
    }

    if (s_rx_signal != NULL) {
        ret = osSemaphoreDelete(s_rx_signal);
        if (ret != osOK) {
            rs485_unlock();
            return BSP_RS485_ERR_MUTEX;
        }
        s_rx_signal = NULL;
    }
    rs485_unlock();

    ret = osMutexDelete(s_bus_mutex);
    if (ret != osOK) {
        return BSP_RS485_ERR_MUTEX;
    }
    s_bus_mutex = NULL;
    s_faulted = false;
    return BSP_RS485_OK;
}

void BSP_Rs485_SetRxMode(void)
{
    /* 自动收发硬件控制方向，软件不需要切换 DE/RE。 */
}

void BSP_Rs485_SetTxMode(void)
{
    /* 自动收发硬件控制方向，软件不需要切换 DE/RE。 */
}

int BSP_Rs485_SetBaud(uint32_t baud)
{
    return BSP_Rs485_Init(baud, BSP_RS485_MODBUS_PARITY,
                          BSP_RS485_MODBUS_DATA_BITS,
                          BSP_RS485_MODBUS_STOP_BITS);
}

int BSP_Rs485_Send(const uint8_t *data, uint16_t len, uint32_t timeout)
{
    HAL_StatusTypeDef status;

    if ((data == NULL) || (len == 0U) || !s_initialized || s_faulted) {
        return HAL_ERROR;
    }
    if (rs485_lock() != BSP_RS485_OK) {
        return HAL_ERROR;
    }

    /* HAL_UART_Transmit() 的阻塞模式会等待最后一个字节发送完成。 */
    status = HAL_UART_Transmit(&BSP_RS485_UART_HANDLE,
                               (uint8_t *)data, len, timeout);
    rs485_unlock();
    return status;
}

int BSP_Rs485_SendString(const char *str)
{
    if (str == NULL) {
        return HAL_ERROR;
    }
    return BSP_Rs485_Send((const uint8_t *)str, (uint16_t)strlen(str), 100U);
}

int BSP_Rs485_RecvByte(uint8_t *data, uint32_t timeout_ms)
{
    uint32_t start;
    uint32_t elapsed;
    uint32_t remaining;
    int ret;

    if ((data == NULL) || !s_initialized || s_faulted) {
        return -1;
    }

    start = HAL_GetTick();
    ret = (int)rs485_lock_for_ms(timeout_ms);
    if (ret != (int)osOK) {
        return ret == (int)osErrorTimeout ? -2 : -1;
    }
    for (;;) {
        ret = rs485_process_dma_locked();
        if (ret != BSP_RS485_OK || s_rx_error_pending ||
            rs485_rx_ring_overflowed(&s_rx_ring)) {
            (void)rs485_restart_rx_locked();
            rs485_unlock();
            return -1;
        }
        if (rs485_rx_ring_pop(&s_rx_ring, data) == 0) {
            rs485_unlock();
            return 0;
        }

        elapsed = HAL_GetTick() - start;
        if (elapsed >= timeout_ms) {
            rs485_unlock();
            return -2;
        }
        remaining = timeout_ms - elapsed;

        if (osKernelGetState() == osKernelRunning) {
            (void)osSemaphoreAcquire(s_rx_signal, rs485_ms_to_ticks(remaining));
        } else {
            /* 仅兼容调度器启动前调用；仍受 timeout_ms 严格限制。 */
            HAL_Delay(1U);
        }
    }
}

int BSP_Rs485_Flush(void)
{
    int count;
    int ret;

    if (!s_initialized || s_faulted || rs485_lock() != BSP_RS485_OK) {
        return -1;
    }

    ret = rs485_process_dma_locked();
    if (ret != BSP_RS485_OK || s_rx_error_pending ||
        rs485_rx_ring_overflowed(&s_rx_ring)) {
        count = -1;
    } else {
        count = (int)rs485_rx_ring_count(&s_rx_ring);
    }
    ret = rs485_restart_rx_locked();
    rs485_unlock();
    return ret == BSP_RS485_OK ? count : -1;
}

void BSP_Rs485_OnRxEvent(UART_HandleTypeDef *huart,
                         uint16_t size,
                         HAL_UART_RxEventTypeTypeDef event_type)
{
    if (!s_initialized || huart == NULL || huart->Instance != USART3) {
        return;
    }

    if (size >= BSP_RS485_RX_DMA_BUFFER_SIZE) {
        size = 0U;
    }
    s_dma_event_position = size;
    s_dma_event_count++;
    if (event_type == HAL_UART_RXEVENT_TC) {
        s_dma_tc_count++;
    }
    s_rx_event_pending = true;
    if (s_rx_signal != NULL) {
        (void)osSemaphoreRelease(s_rx_signal);
    }
}

void BSP_Rs485_OnUartError(UART_HandleTypeDef *huart)
{
    if (!s_initialized || huart == NULL || huart->Instance != USART3) {
        return;
    }

    s_rx_error_pending = true;
    s_rx_error_count++;
    if (s_rx_signal != NULL) {
        (void)osSemaphoreRelease(s_rx_signal);
    }
}
