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
static int rs485_lock(void)
{
    if (s_bus_mutex == NULL) {
        return BSP_RS485_ERR_NOT_INITIALIZED;
    }

    return osMutexAcquire(s_bus_mutex, osWaitForever) == osOK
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

/* 将固定的 19200 8N1 配置真正写入 HAL，而不是只在上层保存参数。 */
static int rs485_apply_uart_config(uint32_t baudrate)
{
    if (HAL_UART_DeInit(&BSP_RS485_UART_HANDLE) != HAL_OK) {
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

    status = HAL_UARTEx_ReceiveToIdle_DMA(&BSP_RS485_UART_HANDLE,
                                          s_dma_rx_buffer,
                                          BSP_RS485_RX_DMA_BUFFER_SIZE);
    if (status != HAL_OK) {
        return BSP_RS485_ERR_UART;
    }

    /* HAL 在循环模式下保持 DMA 接收；HT/TC/IDLE 均通过统一回调报告。 */
    s_processed_position = rs485_dma_position();
    s_processed_event_count = s_dma_event_count;
    s_processed_tc_count = s_dma_tc_count;
    s_dma_event_position = s_processed_position;
    s_rx_event_pending = false;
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
    HAL_StatusTypeDef stop_status;
    int ret;

    stop_status = HAL_UART_DMAStop(&BSP_RS485_UART_HANDLE);
    rs485_clear_uart_errors();
    rs485_rx_ring_flush(&s_rx_ring);
    rs485_reset_dma_tracking();

    ret = rs485_start_dma_locked();
    if (ret != BSP_RS485_OK ||
        (stop_status != HAL_OK && stop_status != HAL_BUSY)) {
        return BSP_RS485_ERR_UART;
    }
    return BSP_RS485_OK;
}

static int rs485_copy_dma_range(uint16_t from, uint16_t to)
{
    size_t first;
    size_t second;
    size_t length;

    if (from >= BSP_RS485_RX_DMA_BUFFER_SIZE ||
        to >= BSP_RS485_RX_DMA_BUFFER_SIZE) {
        return -1;
    }

    if (from == to) {
        return 0;
    }

    if (to > from) {
        return rs485_rx_ring_push(&s_rx_ring, &s_dma_rx_buffer[from],
                                  (size_t)(to - from));
    }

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
    if (rs485_rx_ring_push(&s_rx_ring, &s_dma_rx_buffer[from], first) != 0) {
        return -1;
    }
    return rs485_rx_ring_push(&s_rx_ring, s_dma_rx_buffer, second);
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
    if (s_rx_error_pending) {
        return BSP_RS485_ERR_UART;
    }

    current = rs485_dma_position();
    event_position = s_dma_event_position;
    event_count = s_dma_event_count;
    tc_count = s_dma_tc_count;
    tc_delta = tc_count - s_processed_tc_count;

    if (event_position >= BSP_RS485_RX_DMA_BUFFER_SIZE) {
        return BSP_RS485_ERR_UART;
    }

    /*
     * 一次 TC 之后，如果当前游标仍位于旧游标之后，无法区分“尚未
     * 回绕”与“已经完整回绕一次后又写入了新数据”；后一种情况会
     * 覆盖 DMA 缓冲区的前半段，继续复制会丢失帧头。因此只有明确
     * 的跨界游标（current < processed）允许交付，其他情况统一报错。
     */
    if (tc_delta > 1U ||
        (tc_delta == 1U && current >= s_processed_position)) {
        return BSP_RS485_ERR_UART;
    }

    if (rs485_copy_dma_range(s_processed_position, current) != 0) {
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
    }
    if (s_rx_signal == NULL) {
        s_rx_signal = osSemaphoreNew(1U, 0U, NULL);
        if (s_rx_signal == NULL) {
            return BSP_RS485_ERR_MUTEX;
        }
    }
    if (s_initialized) {
        /* libmodbus 再次 Init 时不能清空正在接收的有效事务数据。 */
        return rs485_uart_config_matches(baudrate)
                   ? BSP_RS485_OK
                   : BSP_RS485_ERR_UART;
    }

    /* CubeMX 通常已经完成一次初始化；配置一致时不重复 DeInit/Init。 */
    if (!rs485_uart_config_matches(baudrate)) {
        ret = rs485_apply_uart_config(baudrate);
        if (ret != BSP_RS485_OK) {
            return ret;
        }
    }

    memset(s_dma_rx_buffer, 0, sizeof(s_dma_rx_buffer));
    rs485_rx_ring_init(&s_rx_ring, s_rx_ring_storage,
                       sizeof(s_rx_ring_storage));
    rs485_reset_dma_tracking();
    s_initialized = true;
    ret = rs485_start_dma_locked();
    if (ret != BSP_RS485_OK) {
        s_initialized = false;
        (void)HAL_UART_DMAStop(&BSP_RS485_UART_HANDLE);
        return ret;
    }
    return BSP_RS485_OK;
}

int BSP_Rs485_DeInit(void)
{
    int ret;

    if (s_bus_mutex == NULL) {
        return BSP_RS485_ERR_NOT_INITIALIZED;
    }
    if (rs485_lock() != BSP_RS485_OK) {
        return BSP_RS485_ERR_MUTEX;
    }

    s_initialized = false;
    (void)HAL_UART_DMAStop(&BSP_RS485_UART_HANDLE);
    rs485_clear_uart_errors();
    rs485_rx_ring_flush(&s_rx_ring);
    rs485_reset_dma_tracking();
    if (s_rx_signal != NULL) {
        (void)osSemaphoreDelete(s_rx_signal);
        s_rx_signal = NULL;
    }
    rs485_unlock();

    ret = osMutexDelete(s_bus_mutex);
    s_bus_mutex = NULL;
    return ret == osOK ? BSP_RS485_OK : BSP_RS485_ERR_MUTEX;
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

    if ((data == NULL) || (len == 0U) || !s_initialized) {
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

    if ((data == NULL) || !s_initialized) {
        return -1;
    }
    if (rs485_lock() != BSP_RS485_OK) {
        return -1;
    }

    start = HAL_GetTick();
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
            (void)osSemaphoreAcquire(s_rx_signal, remaining);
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

    if (!s_initialized || rs485_lock() != BSP_RS485_OK) {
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
