#include <string.h>

#include "aux_io.h"
#include "diagnostics_w25q64_storage.h"
#include "stm32_reset_capture.h"
#include "w25q64_nor.h"
#include "w25q64_spi2_adapter.h"

int stm32_reset_capture_init(struct stm32_reset_capture *capture)
{
    if (capture == NULL) {
        return STM32_RESET_CAPTURE_ERR_INVALID_ARGUMENT;
    }
    memset(capture, 0, sizeof(*capture));
    return STM32_RESET_CAPTURE_OK;
}

int aux_io_init(struct aux_io *io, const struct aux_io_config *config)
{
    if (io == NULL) {
        return AUX_IO_ERR_INVALID_ARGUMENT;
    }
    memset(io, 0, sizeof(*io));
    if (config != NULL) {
        io->config = *config;
    }
    io->initialized = true;
    return AUX_IO_OK;
}

void diagnostics_w25q64_storage_deinit(
    struct diagnostics_w25q64_storage *adapter)
{
    if (adapter != NULL) {
        memset(adapter, 0, sizeof(*adapter));
    }
}

int diagnostics_w25q64_storage_init(
    struct diagnostics_w25q64_storage *adapter,
    struct w25q64_nor *nor,
    const struct w25q64_nor_layout_region *region)
{
    if (adapter == NULL || nor == NULL || region == NULL) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    memset(adapter, 0, sizeof(*adapter));
    adapter->nor = nor;
    adapter->region_start_address = region->start_address;
    adapter->region_sector_count = region->sector_count;
    adapter->legacy_start_address = region->start_address;
    adapter->initialized = 1U;
    return DIAGNOSTICS_OK;
}

int diagnostics_w25q64_storage_bind(
    struct diagnostics_storage *storage,
    struct diagnostics_w25q64_storage *adapter)
{
    (void)storage;
    (void)adapter;
    return DIAGNOSTICS_ERR_INVALID;
}

int w25q64_spi2_adapter_init(
    struct w25q64_spi2_adapter *adapter,
    const struct w25q64_spi2_adapter_config *config)
{
    if (adapter == NULL || config == NULL) {
        return W25Q64_SPI2_ADAPTER_ERR_INVALID_ARGUMENT;
    }
    memset(adapter, 0, sizeof(*adapter));
    adapter->hspi = config->hspi;
    adapter->cs_port = config->cs_port;
    adapter->cs_pin = config->cs_pin;
    adapter->transfer_timeout_ms = config->transfer_timeout_ms;
    adapter->initialized = true;
    return W25Q64_SPI2_ADAPTER_OK;
}

void w25q64_spi2_adapter_deinit(struct w25q64_spi2_adapter *adapter)
{
    if (adapter != NULL) {
        memset(adapter, 0, sizeof(*adapter));
    }
}

int w25q64_spi2_adapter_init_nor(
    struct w25q64_spi2_adapter *adapter,
    struct w25q64_nor *nor,
    uint32_t operation_timeout_ms,
    uint32_t poll_interval_ms)
{
    (void)adapter;
    (void)nor;
    (void)operation_timeout_ms;
    (void)poll_interval_ms;
    return W25Q64_SPI2_ADAPTER_ERR_NOT_INITIALIZED;
}

int w25q64_nor_read_jedec_id(struct w25q64_nor *nor, uint8_t jedec_id[3])
{
    (void)nor;
    if (jedec_id != NULL) {
        memset(jedec_id, 0, 3U);
    }
    return W25Q64_NOR_ERR_NOT_INITIALIZED;
}

bool w25q64_nor_is_expected_jedec_id(const uint8_t jedec_id[3])
{
    (void)jedec_id;
    return false;
}

int w25q64_nor_layout_default(struct w25q64_nor_layout *layout)
{
    if (layout == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }
    memset(layout, 0, sizeof(*layout));
    return W25Q64_NOR_OK;
}

int w25q64_nor_layout_validate(const struct w25q64_nor_layout *layout)
{
    return layout == NULL ? W25Q64_NOR_ERR_INVALID_ARGUMENT : W25Q64_NOR_OK;
}

void w25q64_nor_deinit(struct w25q64_nor *nor)
{
    if (nor != NULL) {
        memset(nor, 0, sizeof(*nor));
    }
}
