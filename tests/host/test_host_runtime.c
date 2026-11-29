#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "host_runtime.h"
#include "queue.h"
#include "test_support.h"

/* host 测试没有 CubeMX 的 usart.c，这里提供 USART2 句柄定义供
 * host_runtime 引用；其 hdmarx/hdmatx 为 NULL，会使第二条链路降级。 */
UART_HandleTypeDef huart2;

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static int runtime_fake_dc_apply(void *context, uint32_t rpm, bool enabled)
{
    (void)context;
    (void)rpm;
    (void)enabled;
    return MOTOR_OK;
}

enum test_event {
    EVENT_AUX_INIT = 1,
    EVENT_DIAGNOSTICS_INIT,
    EVENT_HEALTH_INIT,
    EVENT_HAL_RX_START,
    EVENT_HAL_DMA_STOP,
    EVENT_AUX_DEINIT,
    EVENT_DIAGNOSTICS_DEINIT,
    EVENT_HEALTH_DEINIT
};

static int g_events[32];
static size_t g_event_count;
static HAL_StatusTypeDef g_hal_rx_status;
static HAL_StatusTypeDef g_hal_tx_status;
static HAL_StatusTypeDef g_hal_dma_stop_status;
static HAL_UART_RxEventTypeTypeDef g_hal_rx_event_type;
static uint32_t g_hal_tick;
static unsigned g_hal_rx_start_calls;
static unsigned g_hal_tx_calls;
static unsigned g_hal_dma_stop_calls;

static void reset_hal_state(void)
{
    memset(g_events, 0, sizeof(g_events));
    g_event_count = 0U;
    g_hal_rx_status = HAL_OK;
    g_hal_tx_status = HAL_OK;
    g_hal_dma_stop_status = HAL_OK;
    g_hal_rx_event_type = HAL_UART_RXEVENT_IDLE;
    g_hal_tick = 0U;
    g_hal_rx_start_calls = 0U;
    g_hal_tx_calls = 0U;
    g_hal_dma_stop_calls = 0U;
}

static void record_event(enum test_event event)
{
    if (g_event_count < sizeof(g_events) / sizeof(g_events[0])) {
        g_events[g_event_count++] = (int)event;
    }
}

uint32_t __test_get_primask(void)
{
    return 0U;
}

void __test_disable_irq(void)
{
}

void __test_enable_irq(void)
{
}

void __test_dmb(void)
{
}

HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *uart)
{
    (void)uart;
    ++g_hal_dma_stop_calls;
    record_event(EVENT_HAL_DMA_STOP);
    return g_hal_dma_stop_status;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(
    UART_HandleTypeDef *uart,
    uint8_t *buffer,
    uint16_t length)
{
    (void)uart;
    (void)buffer;
    (void)length;
    ++g_hal_rx_start_calls;
    record_event(EVENT_HAL_RX_START);
    return g_hal_rx_status;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(
    UART_HandleTypeDef *uart,
    uint8_t *buffer,
    uint16_t length)
{
    (void)uart;
    (void)buffer;
    (void)length;
    ++g_hal_tx_calls;
    return g_hal_tx_status;
}

HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(
    UART_HandleTypeDef *uart)
{
    (void)uart;
    return g_hal_rx_event_type;
}

uint32_t HAL_GetTick(void)
{
    return g_hal_tick;
}

void BSP_Rs485_OnRxEvent(UART_HandleTypeDef *huart,
                         uint16_t size,
                         HAL_UART_RxEventTypeTypeDef event_type)
{
    (void)huart;
    (void)size;
    (void)event_type;
}

void BSP_Rs485_OnUartError(UART_HandleTypeDef *huart)
{
    (void)huart;
}

struct test_host_runtime_queue {
    UBaseType_t length;
    UBaseType_t item_size;
    UBaseType_t head;
    UBaseType_t tail;
    UBaseType_t count;
    uint8_t *storage;
};

QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t item_size)
{
    struct test_host_runtime_queue *queue;

    if (length == 0U || item_size == 0U) {
        return NULL;
    }
    queue = (struct test_host_runtime_queue *)calloc(1U, sizeof(*queue));
    if (queue == NULL) {
        return NULL;
    }
    queue->storage = (uint8_t *)calloc((size_t)length, (size_t)item_size);
    if (queue->storage == NULL) {
        free(queue);
        return NULL;
    }
    queue->length = length;
    queue->item_size = item_size;
    return queue;
}

BaseType_t xQueueSend(QueueHandle_t handle,
                      const void *item,
                      TickType_t ticks_to_wait)
{
    struct test_host_runtime_queue *queue = handle;

    (void)ticks_to_wait;
    if (queue == NULL || item == NULL || queue->count >= queue->length) {
        return pdFALSE;
    }
    memcpy(queue->storage +
               (size_t)queue->tail * (size_t)queue->item_size,
           item,
           (size_t)queue->item_size);
    queue->tail = (queue->tail + 1U) % queue->length;
    ++queue->count;
    return pdPASS;
}

BaseType_t xQueueReceive(QueueHandle_t handle,
                         void *item,
                         TickType_t ticks_to_wait)
{
    struct test_host_runtime_queue *queue = handle;

    (void)ticks_to_wait;
    if (queue == NULL || item == NULL || queue->count == 0U) {
        return pdFALSE;
    }
    memcpy(item,
           queue->storage +
               (size_t)queue->head * (size_t)queue->item_size,
           (size_t)queue->item_size);
    queue->head = (queue->head + 1U) % queue->length;
    --queue->count;
    return pdPASS;
}

UBaseType_t uxQueueMessagesWaiting(QueueHandle_t handle)
{
    const struct test_host_runtime_queue *queue = handle;

    return queue == NULL ? 0U : queue->count;
}

void vQueueDelete(QueueHandle_t handle)
{
    struct test_host_runtime_queue *queue = handle;

    if (queue != NULL) {
        free(queue->storage);
        free(queue);
    }
}

struct uart_fixture {
    UART_HandleTypeDef uart;
    DMA_HandleTypeDef rx_dma;
    DMA_HandleTypeDef tx_dma;
};

static void uart_fixture_init(struct uart_fixture *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    fixture->uart.Instance = USART1;
    fixture->uart.hdmarx = &fixture->rx_dma;
    fixture->uart.hdmatx = &fixture->tx_dma;
    fixture->rx_dma.Parent = &fixture->uart;
    fixture->tx_dma.Parent = &fixture->uart;
    fixture->rx_dma.Init.Mode = DMA_NORMAL;
    fixture->tx_dma.Init.Mode = DMA_NORMAL;
}

enum dependency_kind {
    DEP_AUX = 1,
    DEP_DIAGNOSTICS,
    DEP_HEALTH
};

struct dependency_probe {
    enum dependency_kind kind;
    int init_result;
    int deinit_result;
    int poll_result;
    int mark_result;
    unsigned init_calls;
    unsigned deinit_calls;
    unsigned poll_calls;
    unsigned mark_calls;
    uint32_t last_init_ms;
    uint32_t last_poll_ms;
    uint32_t last_mark_ms;
    uint32_t marked_components;
};

static int dependency_init(void *context, uint32_t now_ms)
{
    struct dependency_probe *probe = context;

    ++probe->init_calls;
    probe->last_init_ms = now_ms;
    record_event((enum test_event)probe->kind);
    return probe->init_result;
}

static int dependency_deinit(void *context)
{
    struct dependency_probe *probe = context;
    enum test_event event = EVENT_AUX_DEINIT;

    ++probe->deinit_calls;
    if (probe->kind == DEP_DIAGNOSTICS) {
        event = EVENT_DIAGNOSTICS_DEINIT;
    } else if (probe->kind == DEP_HEALTH) {
        event = EVENT_HEALTH_DEINIT;
    }
    record_event(event);
    return probe->deinit_result;
}

static int dependency_poll(void *context, uint32_t now_ms)
{
    struct dependency_probe *probe = context;

    ++probe->poll_calls;
    probe->last_poll_ms = now_ms;
    return probe->poll_result;
}

static int dependency_mark_progress(void *context,
                                     uint32_t component,
                                     uint32_t now_ms)
{
    struct dependency_probe *probe = context;

    ++probe->mark_calls;
    probe->marked_components |= component;
    probe->last_mark_ms = now_ms;
    return probe->mark_result;
}

static struct host_runtime_config make_config(
    struct dependency_probe *aux,
    struct dependency_probe *diagnostics,
    struct dependency_probe *health)
{
    struct host_runtime_config config;

    memset(&config, 0, sizeof(config));
    config.aux_io_dependency = (struct host_runtime_dependency){
        .context = aux,
        .init = dependency_init,
        .deinit = dependency_deinit,
        .poll = dependency_poll,
        .mark_progress = NULL
    };
    config.diagnostics_storage_dependency = (struct host_runtime_dependency){
        .context = diagnostics,
        .init = dependency_init,
        .deinit = dependency_deinit,
        .poll = dependency_poll,
        .mark_progress = NULL
    };
    config.health_dependency = (struct host_runtime_dependency){
        .context = health,
        .init = dependency_init,
        .deinit = dependency_deinit,
        .poll = dependency_poll,
        .mark_progress = dependency_mark_progress
    };
    return config;
}

static int make_runtime_diagnostic(struct host_protocol_frame *frame,
                                   uint16_t sequence,
                                   uint8_t marker)
{
    if (frame == NULL) {
        return 1;
    }

    host_protocol_frame_init(frame,
                             HOST_PROTOCOL_TYPE_DIAGNOSTIC,
                             sequence,
                             HOST_PROTOCOL_DIAGNOSTIC_COMMAND,
                             0U);
    frame->payload_length = HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH;
    memset(frame->payload, 0, frame->payload_length);
    frame->payload[0] = HOST_PROTOCOL_DIAGNOSTIC_VERSION;
    frame->payload[1] = (uint8_t)(HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST |
                                  HOST_PROTOCOL_DIAGNOSTIC_FLAG_LAST);
    frame->payload[2] = marker;
    frame->payload[6] = 1U;
    frame->payload[8] = HOST_PROTOCOL_DIAGNOSTIC_RECORD_KIND_EVENT;
    frame->payload[9] = 0U;
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK ? 0 : 1;
}

static int make_runtime_response(struct host_protocol_frame *frame,
                                 uint16_t sequence,
                                 uint8_t command,
                                 uint8_t axis,
                                 uint16_t result)
{
    if (frame == NULL) {
        return 1;
    }

    host_protocol_frame_init(frame,
                             HOST_PROTOCOL_TYPE_RESPONSE,
                             sequence,
                             command,
                             axis);
    frame->payload_length = 2U;
    frame->payload[0] = (uint8_t)(result & 0xFFU);
    frame->payload[1] = (uint8_t)((result >> 8U) & 0xFFU);
    return host_protocol_validate_frame(frame) == HOST_PROTOCOL_OK ? 0 : 1;
}

static int test_stm32_tx_peek_commit_preserves_diagnostic_on_busy(void)
{
    struct host_transport transport = {0};
    struct host_transport_stm32 adapter = {0};
    struct uart_fixture uart;
    struct host_protocol_frame diagnostic;
    struct host_protocol_frame response;
    struct host_transport_queue_status queue_status;
    uint8_t expected[HOST_PROTOCOL_MAX_FRAME_SIZE];
    size_t expected_length = 0U;

    uart_fixture_init(&uart);
    reset_hal_state();
    CHECK(host_transport_init(&transport) == HOST_TRANSPORT_OK);
    CHECK(host_transport_stm32_init(&adapter, &uart.uart, &transport) ==
          HOST_TRANSPORT_STM32_OK);
    CHECK(make_runtime_diagnostic(&diagnostic, 80U, 0xD1U) == 0);
    CHECK(make_runtime_response(&response,
                        81U,
                        HOST_PROTOCOL_CMD_ENABLE,
                        1U,
                        HOST_PROTOCOL_RESULT_OK) == 0);
    CHECK(host_transport_enqueue_tx_frame(
              &transport,
              &diagnostic,
              HOST_TRANSPORT_TX_PRIORITY_DIAGNOSTIC) == HOST_TRANSPORT_OK);

    g_hal_tx_status = HAL_BUSY;
    CHECK(host_transport_stm32_pump_tx(&adapter) ==
          HOST_TRANSPORT_STM32_ERR_TX_BUSY);
    CHECK(adapter.tx_active == 0U);
    CHECK(adapter.tx_pending == 0U);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_diagnostic_count == 1U);

    /* A response arriving while the UART is busy must preempt the retained
     * diagnostic, without losing or reclassifying that diagnostic frame. */
    CHECK(host_transport_enqueue_tx_frame(
              &transport,
              &response,
              HOST_TRANSPORT_TX_PRIORITY_RESPONSE) == HOST_TRANSPORT_OK);
    g_hal_tx_status = HAL_OK;
    CHECK(host_transport_stm32_pump_tx(&adapter) == HOST_TRANSPORT_STM32_OK);
    CHECK(adapter.tx_active != 0U);
    CHECK(adapter.tx_pending == 0U);
    CHECK(host_protocol_encode(&response, expected, sizeof(expected),
                               &expected_length) == HOST_PROTOCOL_OK);
    CHECK(adapter.tx_dma_length == expected_length);
    CHECK(memcmp(adapter.tx_dma_buffer, expected, expected_length) == 0);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_priority_count == 0U);
    CHECK(queue_status.tx_diagnostic_count == 1U);

    host_transport_stm32_on_tx_complete(&adapter);
    CHECK(!host_transport_stm32_is_tx_busy(&adapter));
    CHECK(host_transport_stm32_pump_tx(&adapter) == HOST_TRANSPORT_STM32_OK);
    CHECK(adapter.tx_active != 0U);
    CHECK(host_protocol_encode(&diagnostic, expected, sizeof(expected),
                               &expected_length) == HOST_PROTOCOL_OK);
    CHECK(adapter.tx_dma_length == expected_length);
    CHECK(memcmp(adapter.tx_dma_buffer, expected, expected_length) == 0);
    CHECK(host_transport_get_queue_status(&transport, &queue_status) ==
          HOST_TRANSPORT_OK);
    CHECK(queue_status.tx_priority_count == 0U);
    CHECK(queue_status.tx_diagnostic_count == 0U);

    host_transport_stm32_on_tx_complete(&adapter);
    CHECK(host_transport_stm32_deinit(&adapter) == HOST_TRANSPORT_STM32_OK);
    return 0;
}

static int test_init_poll_deinit_lifecycle(void)
{
    struct host_runtime runtime = {0};
    struct uart_fixture uart;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct dependency_probe aux = {.kind = DEP_AUX};
    struct dependency_probe diagnostics = {.kind = DEP_DIAGNOSTICS};
    struct dependency_probe health = {.kind = DEP_HEALTH};
    struct host_runtime_config config = make_config(&aux, &diagnostics, &health);

    uart_fixture_init(&uart);
    reset_hal_state();

    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 100U,
                                        &config) == HOST_RUNTIME_OK);
    CHECK(runtime.initialized != 0U);
    CHECK(runtime.service_ready != 0U);
    CHECK(runtime.transport_ready != 0U);
    CHECK(runtime.dc_motor == &runtime.default_dc_motor);
    CHECK(runtime.motor_worker.dc == runtime.dc_motor);
    CHECK(runtime.service.dispatch.dc == runtime.dc_motor);
    CHECK(!runtime.default_dc_motor.config.configured);
    CHECK(aux.init_calls == 1U);
    CHECK(diagnostics.init_calls == 1U);
    CHECK(health.init_calls == 1U);
    CHECK(aux.last_init_ms == 100U);
    CHECK(diagnostics.last_init_ms == 100U);
    CHECK(health.last_init_ms == 100U);
    CHECK(g_event_count >= 4U);
    CHECK(g_events[0] == EVENT_AUX_INIT);
    CHECK(g_events[1] == EVENT_DIAGNOSTICS_INIT);
    CHECK(g_events[2] == EVENT_HEALTH_INIT);
    CHECK(g_events[3] == EVENT_HAL_RX_START);

    CHECK(host_runtime_poll(&runtime, 123U) == HOST_RUNTIME_OK);
    CHECK(runtime.last_now_ms == 123U);
    CHECK(aux.poll_calls == 1U);
    CHECK(diagnostics.poll_calls == 1U);
    CHECK(health.poll_calls == 1U);
    CHECK(health.marked_components &
          HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE);
    CHECK(health.marked_components &
          HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE);
    CHECK(health.last_mark_ms == 123U);
    CHECK(host_runtime_mark_health_progress(
              &runtime, HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK, 124U) ==
          HOST_RUNTIME_OK);
    CHECK(health.marked_components & HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK);
    CHECK(health.last_mark_ms == 124U);
    CHECK(host_runtime_poll(&runtime, 223U) == HOST_RUNTIME_OK);
    {
        struct diagnostics_prefault_sample samples[
            DIAGNOSTICS_PREFAULT_CAPACITY];
        size_t sample_count = 0U;

        CHECK(host_runtime_read_prefault_snapshot(
                  &runtime, samples, DIAGNOSTICS_PREFAULT_CAPACITY,
                  &sample_count) == DIAGNOSTICS_PREFAULT_OK);
        CHECK(sample_count == 2U);
        CHECK(samples[1].timestamp_ms == 223U);
        CHECK((samples[1].health.task_health &
               HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE) != 0U);
        CHECK((samples[1].health.task_health &
               HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK) != 0U);
        CHECK((samples[1].health.task_health &
               HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE) != 0U);
    }

    CHECK(host_runtime_poll(&runtime, 700U) == HOST_RUNTIME_OK);
    {
        struct diagnostics_prefault_sample samples[
            DIAGNOSTICS_PREFAULT_CAPACITY];
        size_t sample_count = 0U;

        CHECK(host_runtime_read_prefault_snapshot(
                  &runtime, samples, DIAGNOSTICS_PREFAULT_CAPACITY,
                  &sample_count) == DIAGNOSTICS_PREFAULT_OK);
        CHECK(sample_count == 3U);
        CHECK((samples[2].health.task_health &
               HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE) != 0U);
        CHECK((samples[2].health.task_health &
               HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE) != 0U);
        CHECK((samples[2].health.task_health &
               HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK) == 0U);
    }
    CHECK(host_runtime_freeze_prefault(&runtime) == DIAGNOSTICS_PREFAULT_OK);

    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);
    CHECK(runtime.initialized == 0U);
    CHECK(aux.deinit_calls == 1U);
    CHECK(diagnostics.deinit_calls == 1U);
    CHECK(health.deinit_calls == 1U);
    CHECK(g_hal_dma_stop_calls == 1U);
    CHECK(host_runtime_poll(&runtime, 125U) ==
          HOST_RUNTIME_ERR_NOT_INITIALIZED);
    CHECK(host_runtime_deinit(&runtime) ==
          HOST_RUNTIME_ERR_NOT_INITIALIZED);
    CHECK(host_runtime_last_error(&runtime) ==
          HOST_RUNTIME_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_dc_motor_config_binds_sync_and_async_paths(void)
{
    struct host_runtime runtime = {0};
    struct uart_fixture uart;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct dependency_probe aux = {.kind = DEP_AUX};
    struct dependency_probe diagnostics = {.kind = DEP_DIAGNOSTICS};
    struct dependency_probe health = {.kind = DEP_HEALTH};
    struct dc_motor supplied_dc = {0};
    struct host_runtime_config config = make_config(&aux, &diagnostics, &health);
    const struct dc_motor_config dc_config = {
        .configured = true,
        .max_rpm = 3000U,
        .apply = runtime_fake_dc_apply
    };

    CHECK(dc_motor_init(&supplied_dc, &dc_config) == MOTOR_OK);
    config.dc_motor = &supplied_dc;
    uart_fixture_init(&uart);
    reset_hal_state();

    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 250U,
                                        &config) == HOST_RUNTIME_OK);
    CHECK(runtime.dc_motor == &supplied_dc);
    CHECK(runtime.motor_worker.dc == &supplied_dc);
    CHECK(runtime.service.dispatch.dc == &supplied_dc);
    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);

    memset(&runtime, 0, sizeof(runtime));
    reset_hal_state();
    CHECK(host_runtime_init_async_with_config(&runtime, &uart.uart, axes, 260U,
                                              &config) == HOST_RUNTIME_OK);
    CHECK(runtime.dc_motor == &supplied_dc);
    CHECK(runtime.motor_async_port.worker.dc == &supplied_dc);
    CHECK(runtime.service.dispatch.dc == &supplied_dc);
    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);
    return 0;
}

static int test_dependency_failure_rolls_back_and_allows_retry(void)
{
    struct host_runtime runtime = {0};
    struct uart_fixture uart;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct dependency_probe aux = {.kind = DEP_AUX};
    struct dependency_probe diagnostics = {.kind = DEP_DIAGNOSTICS};
    struct dependency_probe health = {
        .kind = DEP_HEALTH,
        .init_result = -77
    };
    struct host_runtime_config config = make_config(&aux, &diagnostics, &health);

    uart_fixture_init(&uart);
    reset_hal_state();

    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 200U,
                                        &config) == -77);
    CHECK(runtime.initialized == 0U);
    CHECK(runtime.service_ready == 0U);
    CHECK(runtime.transport_ready == 0U);
    CHECK(aux.init_calls == 1U);
    CHECK(diagnostics.init_calls == 1U);
    CHECK(health.init_calls == 1U);
    CHECK(aux.deinit_calls == 1U);
    CHECK(diagnostics.deinit_calls == 1U);
    CHECK(health.deinit_calls == 0U);
    CHECK(g_hal_rx_start_calls == 0U);
    CHECK(host_runtime_deinit(&runtime) ==
          HOST_RUNTIME_ERR_NOT_INITIALIZED);

    health.init_result = HOST_RUNTIME_OK;
    reset_hal_state();
    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 201U,
                                        &config) == HOST_RUNTIME_OK);
    CHECK(aux.init_calls == 2U);
    CHECK(diagnostics.init_calls == 2U);
    CHECK(health.init_calls == 2U);
    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);
    CHECK(aux.deinit_calls == 2U);
    CHECK(diagnostics.deinit_calls == 2U);
    CHECK(health.deinit_calls == 1U);
    return 0;
}

static int test_repeated_initialization_is_rejected(void)
{
    struct host_runtime runtime = {0};
    struct uart_fixture uart;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct dependency_probe aux = {.kind = DEP_AUX};
    struct dependency_probe diagnostics = {.kind = DEP_DIAGNOSTICS};
    struct dependency_probe health = {.kind = DEP_HEALTH};
    struct host_runtime_config config = make_config(&aux, &diagnostics, &health);
    unsigned rx_start_calls;

    uart_fixture_init(&uart);
    reset_hal_state();
    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 300U,
                                        &config) == HOST_RUNTIME_OK);
    rx_start_calls = g_hal_rx_start_calls;
    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 301U,
                                        &config) ==
          HOST_RUNTIME_ERR_ALREADY_INITIALIZED);
    CHECK(aux.init_calls == 1U);
    CHECK(diagnostics.init_calls == 1U);
    CHECK(health.init_calls == 1U);
    CHECK(g_hal_rx_start_calls == rx_start_calls);
    CHECK(runtime.last_now_ms == 300U);

    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);
    CHECK(host_runtime_init(&runtime, &uart.uart, axes, 302U) ==
          HOST_RUNTIME_OK);
    CHECK(runtime.initialized != 0U);
    CHECK(host_runtime_poll(&runtime, 303U) == HOST_RUNTIME_OK);
    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);
    return 0;
}

static int test_poll_propagates_dependency_error_and_remembers_it(void)
{
    struct host_runtime runtime = {0};
    struct uart_fixture uart;
    struct motor_base *axes[HOST_DISPATCH_AXIS_COUNT] = {0};
    struct dependency_probe aux = {
        .kind = DEP_AUX,
        .poll_result = -81
    };
    struct dependency_probe diagnostics = {.kind = DEP_DIAGNOSTICS};
    struct dependency_probe health = {.kind = DEP_HEALTH};
    struct host_runtime_config config = make_config(&aux, &diagnostics, &health);

    uart_fixture_init(&uart);
    reset_hal_state();
    CHECK(host_runtime_init_with_config(&runtime, &uart.uart, axes, 400U,
                                        &config) == HOST_RUNTIME_OK);
    CHECK(host_runtime_poll(&runtime, 401U) == -81);
    CHECK(host_runtime_last_error(&runtime) == -81);
    CHECK(aux.poll_calls == 1U);
    CHECK(diagnostics.poll_calls == 1U);
    CHECK(health.poll_calls == 1U);
    CHECK(health.marked_components &
          HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE);
    CHECK(host_runtime_deinit(&runtime) == HOST_RUNTIME_OK);
    return 0;
}

int main(void)
{
    int failures = 0;

    failures += test_stm32_tx_peek_commit_preserves_diagnostic_on_busy();
    failures += test_init_poll_deinit_lifecycle();
    failures += test_dc_motor_config_binds_sync_and_async_paths();
    failures += test_dependency_failure_rolls_back_and_allows_retry();
    failures += test_repeated_initialization_is_rejected();
    failures += test_poll_propagates_dependency_error_and_remembers_it();

    if (failures != 0) {
        fprintf(stderr, "%d host_runtime test(s) failed\n", failures);
        return 1;
    }
    puts("host_runtime tests: PASS");
    return 0;
}
