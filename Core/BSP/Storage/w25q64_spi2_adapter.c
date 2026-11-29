/**
 * @file w25q64_spi2_adapter.c
 * @brief STM32F4 HAL callback bridge for W25Q64 on SPI2.
 */
#include "w25q64_spi2_adapter.h"

#include <string.h>

static bool w25q64_spi2_adapter_valid_pin(uint16_t pin)
{
    /* GPIO_PIN_x values are one-hot masks; GPIO_PIN_ALL is intentionally not
     * accepted because the adapter owns exactly one software CS line. */
    return pin != 0U && (pin & (uint16_t)(pin - 1U)) == 0U;
}

static bool w25q64_spi2_adapter_valid_spi_config(
    const SPI_HandleTypeDef *hspi)
{
    if (hspi == NULL) {
        return false;
    }

    /* This is deliberately a SPI2 adapter, not a generic SPI bus wrapper.
     * The board's MX_SPI2_Init() owns peripheral setup; reject a different
     * handle or a compatible-looking mode so a W25Q64 cannot be attached to
     * an accidentally supplied peripheral. */
    return hspi->Instance == SPI2 &&
           hspi->Init.Mode == SPI_MODE_MASTER &&
           hspi->Init.Direction == SPI_DIRECTION_2LINES &&
           hspi->Init.DataSize == SPI_DATASIZE_8BIT &&
           hspi->Init.CLKPolarity == SPI_POLARITY_HIGH &&
           hspi->Init.CLKPhase == SPI_PHASE_2EDGE &&
           hspi->Init.NSS == SPI_NSS_SOFT &&
           hspi->Init.FirstBit == SPI_FIRSTBIT_MSB &&
           hspi->Init.TIMode == SPI_TIMODE_DISABLE &&
           hspi->Init.CRCCalculation == SPI_CRCCALCULATION_DISABLE;
}

static uint32_t w25q64_spi2_adapter_normalize_timeout(uint32_t timeout_ms)
{
    if (timeout_ms == 0U) {
        return W25Q64_SPI2_ADAPTER_DEFAULT_TIMEOUT_MS;
    }
    if (timeout_ms > W25Q64_SPI2_ADAPTER_MAX_TIMEOUT_MS ||
        timeout_ms == HAL_MAX_DELAY) {
        return W25Q64_SPI2_ADAPTER_MAX_TIMEOUT_MS;
    }
    return timeout_ms;
}

static bool w25q64_spi2_adapter_ready(
    const struct w25q64_spi2_adapter *adapter)
{
    return adapter != NULL && adapter->initialized &&
           adapter->hspi != NULL && adapter->cs_port != NULL &&
           w25q64_spi2_adapter_valid_pin(adapter->cs_pin);
}

static void w25q64_spi2_adapter_release_cs(
    const struct w25q64_spi2_adapter *adapter)
{
    if (adapter == NULL || !adapter->initialized ||
        adapter->cs_port == NULL ||
        !w25q64_spi2_adapter_valid_pin(adapter->cs_pin)) {
        return;
    }

    /* HAL GPIO writes are void-returning, so this is the strongest available
     * best-effort cleanup for every failed transfer path. */
    HAL_GPIO_WritePin(adapter->cs_port, adapter->cs_pin, GPIO_PIN_SET);
}

static int w25q64_spi2_adapter_chip_select(void *context, bool asserted)
{
    struct w25q64_spi2_adapter *adapter =
        (struct w25q64_spi2_adapter *)context;

    if (!w25q64_spi2_adapter_ready(adapter)) {
        return W25Q64_SPI2_ADAPTER_ERR_NOT_INITIALIZED;
    }

    /* W25Q64 CS is active low.  The caller still chooses the actual pin. */
    HAL_GPIO_WritePin(adapter->cs_port,
                      adapter->cs_pin,
                      asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
    return W25Q64_SPI2_ADAPTER_OK;
}

static int w25q64_spi2_adapter_transfer(void *context,
                                        const uint8_t *tx,
                                        uint8_t *rx,
                                        size_t length)
{
    struct w25q64_spi2_adapter *adapter =
        (struct w25q64_spi2_adapter *)context;
    uint8_t tx_dummy[W25Q64_SPI2_ADAPTER_CHUNK_BYTES];
    uint8_t rx_dummy[W25Q64_SPI2_ADAPTER_CHUNK_BYTES];
    const uint8_t *tx_chunk;
    uint8_t *rx_chunk;
    size_t remaining = length;
    uint32_t start_tick;

    if (!w25q64_spi2_adapter_ready(adapter)) {
        return W25Q64_SPI2_ADAPTER_ERR_NOT_INITIALIZED;
    }
    if (length == 0U) {
        return W25Q64_SPI2_ADAPTER_OK;
    }

    start_tick = HAL_GetTick();
    memset(tx_dummy, 0xFF, sizeof(tx_dummy));
    while (remaining != 0U) {
        size_t chunk = remaining;
        uint32_t elapsed_ms = HAL_GetTick() - start_tick;
        uint32_t remaining_timeout_ms;
        HAL_StatusTypeDef status;

        if (elapsed_ms >= adapter->transfer_timeout_ms) {
            /* The budget covers the complete command/data callback, not each
             * 256-byte chunk independently.  Unsigned subtraction above is
             * wrap-safe for these bounded (< 2^31 ms) intervals. */
            adapter->last_hal_status = HAL_TIMEOUT;
            adapter->last_hal_error_code = adapter->hspi->ErrorCode;
            w25q64_spi2_adapter_release_cs(adapter);
            return W25Q64_SPI2_ADAPTER_ERR_HAL;
        }
        remaining_timeout_ms =
            adapter->transfer_timeout_ms - elapsed_ms;

        if (chunk > sizeof(tx_dummy)) {
            chunk = sizeof(tx_dummy);
        }

        tx_chunk = tx != NULL ? tx : tx_dummy;
        rx_chunk = rx != NULL ? rx : rx_dummy;
        status = HAL_SPI_TransmitReceive(adapter->hspi,
                                         tx_chunk,
                                         rx_chunk,
                                         (uint16_t)chunk,
                                         remaining_timeout_ms);
        adapter->last_hal_status = status;
        adapter->last_hal_error_code = adapter->hspi->ErrorCode;
        if (status != HAL_OK) {
            /* A failed transfer must not leave the flash selected.  This is
             * safe when the NOR layer also performs its normal deselect. */
            w25q64_spi2_adapter_release_cs(adapter);
            return W25Q64_SPI2_ADAPTER_ERR_HAL;
        }

        if (tx != NULL) {
            tx += chunk;
        }
        if (rx != NULL) {
            rx += chunk;
        }
        remaining -= chunk;
    }

    return W25Q64_SPI2_ADAPTER_OK;
}

static uint32_t w25q64_spi2_adapter_now_ms(void *context)
{
    (void)context;
    return HAL_GetTick();
}

static void w25q64_spi2_adapter_delay_ms(void *context,
                                          uint32_t delay_ms)
{
    (void)context;
    HAL_Delay(delay_ms);
}

int w25q64_spi2_adapter_init(
    struct w25q64_spi2_adapter *adapter,
    const struct w25q64_spi2_adapter_config *config)
{
    if (adapter == NULL || config == NULL || config->hspi == NULL ||
        config->cs_port == NULL || !w25q64_spi2_adapter_valid_pin(config->cs_pin)) {
        return W25Q64_SPI2_ADAPTER_ERR_INVALID_ARGUMENT;
    }
    if (!w25q64_spi2_adapter_valid_spi_config(config->hspi)) {
        return W25Q64_SPI2_ADAPTER_ERR_CONFIGURATION;
    }

    memset(adapter, 0, sizeof(*adapter));
    adapter->hspi = config->hspi;
    adapter->cs_port = config->cs_port;
    adapter->cs_pin = config->cs_pin;
    adapter->transfer_timeout_ms =
        w25q64_spi2_adapter_normalize_timeout(config->transfer_timeout_ms);
    adapter->last_hal_status = HAL_OK;
    adapter->last_hal_error_code = HAL_SPI_ERROR_NONE;

    /* The caller owns GPIO configuration and clock enable. */
    HAL_GPIO_WritePin(adapter->cs_port, adapter->cs_pin, GPIO_PIN_SET);
    adapter->initialized = true;
    return W25Q64_SPI2_ADAPTER_OK;
}

void w25q64_spi2_adapter_deinit(struct w25q64_spi2_adapter *adapter)
{
    if (adapter == NULL) {
        return;
    }

    w25q64_spi2_adapter_release_cs(adapter);
    memset(adapter, 0, sizeof(*adapter));
}

int w25q64_spi2_adapter_make_nor_config(
    struct w25q64_spi2_adapter *adapter,
    struct w25q64_nor_config *nor_config,
    uint32_t operation_timeout_ms,
    uint32_t poll_interval_ms)
{
    if (!w25q64_spi2_adapter_ready(adapter) || nor_config == NULL) {
        return adapter == NULL || nor_config == NULL
                   ? W25Q64_SPI2_ADAPTER_ERR_INVALID_ARGUMENT
                   : W25Q64_SPI2_ADAPTER_ERR_NOT_INITIALIZED;
    }

    memset(nor_config, 0, sizeof(*nor_config));
    nor_config->bus.context = adapter;
    nor_config->bus.chip_select = w25q64_spi2_adapter_chip_select;
    nor_config->bus.transfer = w25q64_spi2_adapter_transfer;
    nor_config->bus.now_ms = w25q64_spi2_adapter_now_ms;
    nor_config->bus.delay_ms = w25q64_spi2_adapter_delay_ms;
    nor_config->operation_timeout_ms = operation_timeout_ms;
    nor_config->poll_interval_ms = poll_interval_ms;
    return W25Q64_SPI2_ADAPTER_OK;
}

int w25q64_spi2_adapter_init_nor(
    struct w25q64_spi2_adapter *adapter,
    struct w25q64_nor *nor,
    uint32_t operation_timeout_ms,
    uint32_t poll_interval_ms)
{
    struct w25q64_nor_config config;
    int result;

    if (nor == NULL) {
        return W25Q64_SPI2_ADAPTER_ERR_INVALID_ARGUMENT;
    }

    result = w25q64_spi2_adapter_make_nor_config(adapter,
                                                   &config,
                                                   operation_timeout_ms,
                                                   poll_interval_ms);
    if (result != W25Q64_SPI2_ADAPTER_OK) {
        return result;
    }
    return w25q64_nor_init(nor, &config);
}

HAL_StatusTypeDef w25q64_spi2_adapter_last_hal_status(
    const struct w25q64_spi2_adapter *adapter)
{
    return adapter != NULL ? adapter->last_hal_status : HAL_ERROR;
}

uint32_t w25q64_spi2_adapter_last_hal_error(
    const struct w25q64_spi2_adapter *adapter)
{
    return adapter != NULL ? adapter->last_hal_error_code : HAL_SPI_ERROR_NONE;
}
