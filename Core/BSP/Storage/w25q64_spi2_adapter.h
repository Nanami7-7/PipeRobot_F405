/**
 * @file w25q64_spi2_adapter.h
 * @brief STM32F4 HAL adapter for the W25Q64 SPI2 NOR driver.
 *
 * This adapter deliberately does not initialize SPI2, GPIO clocks, or the
 * FreeRTOS scheduler.  The caller owns board initialization and supplies the
 * software chip-select GPIO.  With the current board configuration this is
 * normally PB12, while SPI2 uses PB13/PB14/PB15 for SCK/MISO/MOSI, but no CS
 * pin is guessed or hard-coded here.  The supplied handle must be the already
 * initialized SPI2 peripheral in mode 3 (CPOL=1, CPHA=1), 8-bit, two-line,
 * MSB-first, software-NSS, Motorola SPI mode; the adapter rejects other
 * configurations.
 */
#ifndef W25Q64_SPI2_ADAPTER_H
#define W25Q64_SPI2_ADAPTER_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "w25q64_nor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define W25Q64_SPI2_ADAPTER_DEFAULT_TIMEOUT_MS \
    UINT32_C(100)
#define W25Q64_SPI2_ADAPTER_MAX_TIMEOUT_MS \
    UINT32_C(1000)
#define W25Q64_SPI2_ADAPTER_CHUNK_BYTES \
    UINT32_C(256)

enum w25q64_spi2_adapter_result {
    W25Q64_SPI2_ADAPTER_OK = 0,
    W25Q64_SPI2_ADAPTER_ERR_INVALID_ARGUMENT = -1,
    W25Q64_SPI2_ADAPTER_ERR_NOT_INITIALIZED = -2,
    W25Q64_SPI2_ADAPTER_ERR_HAL = -3,
    W25Q64_SPI2_ADAPTER_ERR_CONFIGURATION = -4,
};

struct w25q64_spi2_adapter_config {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint32_t transfer_timeout_ms;
};

struct w25q64_spi2_adapter {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    /* One wall-clock budget for the whole callback, including all chunks. */
    uint32_t transfer_timeout_ms;
    HAL_StatusTypeDef last_hal_status;
    uint32_t last_hal_error_code;
    bool initialized;
};

/*
 * Bind an already configured SPI handle and caller-selected software CS.
 * The SPI handle must be the configured SPI2 handle with the mode-3 settings
 * documented above before this call.  The adapter does not call
 * MX_SPI2_Init(), enable clocks, or configure PB12/PB13/PB14/PB15.
 * No GPIO mode/clock or SPI peripheral initialization is performed here.
 * The CS pin is driven inactive (high) after successful validation.
 */
int w25q64_spi2_adapter_init(
    struct w25q64_spi2_adapter *adapter,
    const struct w25q64_spi2_adapter_config *config);

/* Deselect the device and invalidate the adapter; does not deinitialize HAL. */
void w25q64_spi2_adapter_deinit(struct w25q64_spi2_adapter *adapter);

/*
 * Build the callback configuration consumed by w25q64_nor_init().  The
 * adapter remains the callback context and must outlive the NOR instance.
 */
int w25q64_spi2_adapter_make_nor_config(
    struct w25q64_spi2_adapter *adapter,
    struct w25q64_nor_config *nor_config,
    uint32_t operation_timeout_ms,
    uint32_t poll_interval_ms);

/* Convenience wrapper around make_nor_config() + w25q64_nor_init(). */
int w25q64_spi2_adapter_init_nor(
    struct w25q64_spi2_adapter *adapter,
    struct w25q64_nor *nor,
    uint32_t operation_timeout_ms,
    uint32_t poll_interval_ms);

/*
 * Last HAL transfer result for diagnostics.  HAL_TIMEOUT and every other
 * non-HAL_OK transfer status map to W25Q64_SPI2_ADAPTER_ERR_HAL; callers can
 * distinguish timeout from other failures with this accessor.
 */
HAL_StatusTypeDef w25q64_spi2_adapter_last_hal_status(
    const struct w25q64_spi2_adapter *adapter);
uint32_t w25q64_spi2_adapter_last_hal_error(
    const struct w25q64_spi2_adapter *adapter);

#ifdef __cplusplus
}
#endif

#endif /* W25Q64_SPI2_ADAPTER_H */
