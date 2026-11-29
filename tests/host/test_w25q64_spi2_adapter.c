#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "w25q64_spi2_adapter.h"

SPI_TypeDef test_spi2_instance;

static uint32_t g_tick;
static uint32_t g_latencies[8];
static size_t g_latency_count;
static size_t g_calls;
static uint32_t g_timeouts[8];
static uint16_t g_sizes[8];
static GPIO_PinState g_cs_state;
static size_t g_cs_writes;
static uint32_t g_hal_error;

static void reset_fake(void)
{
    g_tick = 0U;
    memset(g_latencies, 0, sizeof(g_latencies));
    memset(g_timeouts, 0, sizeof(g_timeouts));
    memset(g_sizes, 0, sizeof(g_sizes));
    g_latency_count = 0U;
    g_calls = 0U;
    g_cs_state = GPIO_PIN_SET;
    g_cs_writes = 0U;
    g_hal_error = UINT32_C(0x1234);
}

uint32_t HAL_GetTick(void)
{
    return g_tick;
}

void HAL_Delay(uint32_t delay_ms)
{
    g_tick += delay_ms;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state)
{
    (void)port;
    (void)pin;
    g_cs_state = state;
    ++g_cs_writes;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi,
                                          const uint8_t *tx,
                                          uint8_t *rx,
                                          uint16_t size,
                                          uint32_t timeout)
{
    uint32_t latency = 0U;
    (void)tx;
    assert(hspi != NULL);
    assert(size > 0U && size <= W25Q64_SPI2_ADAPTER_CHUNK_BYTES);
    assert(g_calls < 8U);
    g_sizes[g_calls] = size;
    g_timeouts[g_calls] = timeout;
    if (g_calls < g_latency_count) {
        latency = g_latencies[g_calls];
    }
    ++g_calls;

    if (latency > timeout) {
        g_tick += timeout;
        hspi->ErrorCode = g_hal_error;
        return HAL_TIMEOUT;
    }

    g_tick += latency;
    hspi->ErrorCode = HAL_SPI_ERROR_NONE;
    if (rx != NULL) {
        memset(rx, 0xA5, size);
    }
    return HAL_OK;
}

static SPI_HandleTypeDef make_valid_spi(void)
{
    SPI_HandleTypeDef hspi;
    memset(&hspi, 0, sizeof(hspi));
    hspi.Instance = SPI2;
    hspi.Init.Mode = SPI_MODE_MASTER;
    hspi.Init.Direction = SPI_DIRECTION_2LINES;
    hspi.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.NSS = SPI_NSS_SOFT;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    return hspi;
}

static struct w25q64_spi2_adapter make_adapter(SPI_HandleTypeDef *hspi,
                                                uint32_t timeout_ms)
{
    static GPIO_TypeDef cs_port;
    struct w25q64_spi2_adapter adapter;
    struct w25q64_spi2_adapter_config config;
    memset(&adapter, 0, sizeof(adapter));
    config.hspi = hspi;
    config.cs_port = &cs_port;
    config.cs_pin = UINT16_C(0x1000);
    config.transfer_timeout_ms = timeout_ms;
    assert(w25q64_spi2_adapter_init(&adapter, &config) ==
           W25Q64_SPI2_ADAPTER_OK);
    return adapter;
}

static struct w25q64_nor_bus make_bus(struct w25q64_spi2_adapter *adapter,
                                      uint32_t operation_timeout_ms)
{
    struct w25q64_nor_config nor_config;
    assert(w25q64_spi2_adapter_make_nor_config(adapter,
                                                &nor_config,
                                                operation_timeout_ms,
                                                1U) ==
           W25Q64_SPI2_ADAPTER_OK);
    return nor_config.bus;
}

static void test_total_timeout_budget_shrinks_across_chunks(void)
{
    SPI_HandleTypeDef hspi = make_valid_spi();
    struct w25q64_spi2_adapter adapter;
    struct w25q64_nor_bus bus;
    uint8_t tx[600] = {0U};
    uint8_t rx[600] = {0U};

    reset_fake();
    g_latencies[0] = 1U;
    g_latencies[1] = 1U;
    g_latencies[2] = 1U;
    g_latency_count = 3U;
    adapter = make_adapter(&hspi, 100U);
    bus = make_bus(&adapter, 1000U);

    assert(bus.chip_select(bus.context, true) == W25Q64_SPI2_ADAPTER_OK);
    assert(bus.transfer(bus.context, tx, rx, sizeof(tx)) ==
           W25Q64_SPI2_ADAPTER_OK);
    assert(g_calls == 3U);
    assert(g_sizes[0] == 256U && g_sizes[1] == 256U && g_sizes[2] == 88U);
    assert(g_timeouts[0] == 100U && g_timeouts[1] == 99U &&
           g_timeouts[2] == 98U);
    assert(g_cs_state == GPIO_PIN_RESET); /* Successful callback keeps CS owned. */
    assert(rx[0] == 0xA5U && rx[599] == 0xA5U);
}

static void test_timeout_is_bounded_across_multiple_chunks(void)
{
    SPI_HandleTypeDef hspi = make_valid_spi();
    struct w25q64_spi2_adapter adapter;
    struct w25q64_nor_bus bus;
    uint8_t tx[600] = {0U};

    reset_fake();
    g_latencies[0] = 30U;
    g_latencies[1] = 30U;
    g_latency_count = 2U;
    adapter = make_adapter(&hspi, 50U);
    bus = make_bus(&adapter, 1000U);
    assert(bus.chip_select(bus.context, true) == W25Q64_SPI2_ADAPTER_OK);

    assert(bus.transfer(bus.context, tx, NULL, sizeof(tx)) ==
           W25Q64_SPI2_ADAPTER_ERR_HAL);
    assert(g_calls == 2U);
    assert(g_timeouts[0] == 50U && g_timeouts[1] == 20U);
    assert(w25q64_spi2_adapter_last_hal_status(&adapter) == HAL_TIMEOUT);
    assert(w25q64_spi2_adapter_last_hal_error(&adapter) == g_hal_error);
    assert(g_cs_state == GPIO_PIN_SET);
}

static void test_elapsed_total_budget_stops_before_next_chunk(void)
{
    SPI_HandleTypeDef hspi = make_valid_spi();
    struct w25q64_spi2_adapter adapter;
    struct w25q64_nor_bus bus;
    uint8_t tx[512] = {0U};

    reset_fake();
    g_latencies[0] = 50U;
    g_latency_count = 1U;
    adapter = make_adapter(&hspi, 50U);
    bus = make_bus(&adapter, 1000U);
    assert(bus.chip_select(bus.context, true) == W25Q64_SPI2_ADAPTER_OK);

    assert(bus.transfer(bus.context, tx, NULL, sizeof(tx)) ==
           W25Q64_SPI2_ADAPTER_ERR_HAL);
    assert(g_calls == 1U);
    assert(w25q64_spi2_adapter_last_hal_status(&adapter) == HAL_TIMEOUT);
    assert(g_cs_state == GPIO_PIN_SET);
}

static void test_deadline_arithmetic_survives_tick_wrap(void)
{
    SPI_HandleTypeDef hspi = make_valid_spi();
    struct w25q64_spi2_adapter adapter;
    struct w25q64_nor_bus bus;
    uint8_t tx[512] = {0U};

    reset_fake();
    g_tick = UINT32_MAX - 10U;
    g_latencies[0] = 15U;
    g_latencies[1] = 10U;
    g_latency_count = 2U;
    adapter = make_adapter(&hspi, 20U);
    bus = make_bus(&adapter, 1000U);
    assert(bus.chip_select(bus.context, true) == W25Q64_SPI2_ADAPTER_OK);

    assert(bus.transfer(bus.context, tx, NULL, sizeof(tx)) ==
           W25Q64_SPI2_ADAPTER_ERR_HAL);
    assert(g_calls == 2U);
    assert(g_timeouts[0] == 20U && g_timeouts[1] == 5U);
    assert(w25q64_spi2_adapter_last_hal_status(&adapter) == HAL_TIMEOUT);
    assert(g_cs_state == GPIO_PIN_SET);
}

static void test_wrong_spi_mode_is_rejected(void)
{
    SPI_HandleTypeDef hspi = make_valid_spi();
    static GPIO_TypeDef cs_port;
    struct w25q64_spi2_adapter adapter;
    struct w25q64_spi2_adapter_config config;

    reset_fake();
    memset(&adapter, 0, sizeof(adapter));
    config.hspi = &hspi;
    config.cs_port = &cs_port;
    config.cs_pin = UINT16_C(0x1000);
    config.transfer_timeout_ms = 100U;
    hspi.Init.CLKPhase = 0U;
    assert(w25q64_spi2_adapter_init(&adapter, &config) ==
           W25Q64_SPI2_ADAPTER_ERR_CONFIGURATION);
    assert(g_cs_writes == 0U);
}

int main(void)
{
    test_total_timeout_budget_shrinks_across_chunks();
    test_timeout_is_bounded_across_multiple_chunks();
    test_elapsed_total_budget_stops_before_next_chunk();
    test_deadline_arithmetic_survives_tick_wrap();
    test_wrong_spi_mode_is_rejected();
    puts("W25Q64 SPI2 adapter tests passed");
    return 0;
}
