/**
 * @file w25q64_nor.c
 * @brief Callback-based W25Q64 SPI NOR implementation.
 */
#include "w25q64_nor.h"

#include <limits.h>
#include <string.h>

static int w25q64_nor_require_initialized(const struct w25q64_nor *nor)
{
    if (nor == NULL || !nor->initialized) {
        return W25Q64_NOR_ERR_NOT_INITIALIZED;
    }
    return W25Q64_NOR_OK;
}

static int w25q64_nor_select(struct w25q64_nor *nor, bool asserted)
{
    if (nor->bus.chip_select(nor->bus.context, asserted) != 0) {
        return W25Q64_NOR_ERR_IO;
    }
    return W25Q64_NOR_OK;
}

static int w25q64_nor_transfer(struct w25q64_nor *nor,
                               const uint8_t *tx,
                               uint8_t *rx,
                               size_t length)
{
    if (length == 0U) {
        return W25Q64_NOR_OK;
    }
    if (nor->bus.transfer(nor->bus.context, tx, rx, length) != 0) {
        return W25Q64_NOR_ERR_IO;
    }
    return W25Q64_NOR_OK;
}

static int w25q64_nor_range_valid(uint32_t address, size_t length)
{
    if (address > W25Q64_NOR_CAPACITY_BYTES) {
        return 0;
    }
    if (length > (size_t)W25Q64_NOR_CAPACITY_BYTES - address) {
        return 0;
    }
    return 1;
}

static uint32_t w25q64_nor_effective_timeout(const struct w25q64_nor *nor,
                                             uint32_t timeout_ms)
{
    if (timeout_ms != 0U) {
        return timeout_ms;
    }
    return nor->operation_timeout_ms;
}

static int w25q64_nor_finish_transaction(struct w25q64_nor *nor,
                                          int result)
{
    int deselect_result = w25q64_nor_select(nor, false);

    if (result != W25Q64_NOR_OK) {
        return result;
    }
    return deselect_result;
}

int w25q64_nor_init(struct w25q64_nor *nor,
                    const struct w25q64_nor_config *config)
{
    if (nor == NULL || config == NULL || config->bus.chip_select == NULL ||
        config->bus.transfer == NULL || config->bus.now_ms == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }

    memset(nor, 0, sizeof(*nor));
    nor->bus = config->bus;
    nor->operation_timeout_ms = config->operation_timeout_ms != 0U
                                    ? config->operation_timeout_ms
                                    : W25Q64_NOR_DEFAULT_TIMEOUT_MS;
    nor->poll_interval_ms = config->poll_interval_ms != 0U
                                ? config->poll_interval_ms
                                : W25Q64_NOR_DEFAULT_POLL_MS;
    nor->initialized = true;
    return W25Q64_NOR_OK;
}

void w25q64_nor_deinit(struct w25q64_nor *nor)
{
    if (nor != NULL) {
        nor->initialized = false;
    }
}

int w25q64_nor_read_jedec_id(struct w25q64_nor *nor,
                             uint8_t jedec_id[3])
{
    uint8_t tx[4] = {W25Q64_NOR_CMD_JEDEC_ID, 0U, 0U, 0U};
    uint8_t rx[4] = {0U, 0U, 0U, 0U};
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK || jedec_id == NULL) {
        return result != W25Q64_NOR_OK ? result : W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }

    result = w25q64_nor_select(nor, true);
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, tx, rx, sizeof(tx));
    }
    result = w25q64_nor_finish_transaction(nor, result);
    if (result == W25Q64_NOR_OK) {
        jedec_id[0] = rx[1];
        jedec_id[1] = rx[2];
        jedec_id[2] = rx[3];
    }
    return result;
}

bool w25q64_nor_is_expected_jedec_id(const uint8_t jedec_id[3])
{
    return jedec_id != NULL &&
           jedec_id[0] == W25Q64_NOR_JEDEC_MANUFACTURER &&
           jedec_id[1] == W25Q64_NOR_JEDEC_MEMORY_TYPE &&
           jedec_id[2] == W25Q64_NOR_JEDEC_CAPACITY;
}

int w25q64_nor_read_status(struct w25q64_nor *nor, uint8_t *status)
{
    uint8_t tx[2] = {W25Q64_NOR_CMD_READ_STATUS_1, 0U};
    uint8_t rx[2] = {0U, 0U};
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK || status == NULL) {
        return result != W25Q64_NOR_OK ? result : W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }

    result = w25q64_nor_select(nor, true);
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, tx, rx, sizeof(tx));
    }
    result = w25q64_nor_finish_transaction(nor, result);
    if (result == W25Q64_NOR_OK) {
        *status = rx[1];
    }
    return result;
}

int w25q64_nor_write_enable(struct w25q64_nor *nor)
{
    uint8_t tx = W25Q64_NOR_CMD_WRITE_ENABLE;
    uint8_t status;
    uint8_t rx = 0U;
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }

    result = w25q64_nor_select(nor, true);
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, &tx, &rx, 1U);
    }
    result = w25q64_nor_finish_transaction(nor, result);
    if (result != W25Q64_NOR_OK) {
        return result;
    }

    result = w25q64_nor_read_status(nor, &status);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    return (status & W25Q64_NOR_STATUS_WEL_MASK) != 0U
               ? W25Q64_NOR_OK
               : W25Q64_NOR_ERR_WRITE_ENABLE;
}

int w25q64_nor_wait_ready(struct w25q64_nor *nor, uint32_t timeout_ms)
{
    uint32_t effective_timeout;
    uint32_t start_ms;
    uint32_t max_polls;
    uint32_t polls = 0U;
    uint8_t status;
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }

    effective_timeout = w25q64_nor_effective_timeout(nor, timeout_ms);
    start_ms = nor->bus.now_ms(nor->bus.context);
    max_polls = effective_timeout / nor->poll_interval_ms;
    if (max_polls < UINT32_MAX) {
        ++max_polls;
    }

    for (;;) {
        result = w25q64_nor_read_status(nor, &status);
        if (result != W25Q64_NOR_OK) {
            return result;
        }
        if ((status & W25Q64_NOR_STATUS_WIP_MASK) == 0U) {
            return W25Q64_NOR_OK;
        }

        if ((uint32_t)(nor->bus.now_ms(nor->bus.context) - start_ms) >=
                effective_timeout ||
            polls >= max_polls) {
            return W25Q64_NOR_ERR_TIMEOUT;
        }
        ++polls;
        if (nor->bus.delay_ms != NULL) {
            nor->bus.delay_ms(nor->bus.context, nor->poll_interval_ms);
        }
    }
}

int w25q64_nor_read(struct w25q64_nor *nor,
                    uint32_t address,
                    void *data,
                    size_t length)
{
    uint8_t header[4];
    uint8_t header_rx[4] = {0U, 0U, 0U, 0U};
    uint8_t dummy[32] = {0U};
    uint8_t *destination = (uint8_t *)data;
    size_t remaining = length;
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    if (length != 0U && data == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }
    if (!w25q64_nor_range_valid(address, length)) {
        return W25Q64_NOR_ERR_RANGE;
    }
    if (length == 0U) {
        return W25Q64_NOR_OK;
    }

    header[0] = W25Q64_NOR_CMD_READ_DATA;
    header[1] = (uint8_t)(address >> 16);
    header[2] = (uint8_t)(address >> 8);
    header[3] = (uint8_t)address;

    result = w25q64_nor_select(nor, true);
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, header, header_rx, sizeof(header));
    }
    while (result == W25Q64_NOR_OK && remaining != 0U) {
        size_t chunk = remaining < sizeof(dummy) ? remaining : sizeof(dummy);
        result = w25q64_nor_transfer(nor, dummy, destination, chunk);
        destination += chunk;
        remaining -= chunk;
    }
    return w25q64_nor_finish_transaction(nor, result);
}

int w25q64_nor_page_program(struct w25q64_nor *nor,
                             uint32_t address,
                             const void *data,
                             size_t length)
{
    uint8_t header[4];
    const uint8_t *source = (const uint8_t *)data;
    size_t page_offset;
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    if (length == 0U || data == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }
    if (!w25q64_nor_range_valid(address, length)) {
        return W25Q64_NOR_ERR_RANGE;
    }
    page_offset = address % W25Q64_NOR_PAGE_SIZE;
    if (length > (size_t)W25Q64_NOR_PAGE_SIZE - page_offset) {
        return W25Q64_NOR_ERR_ALIGNMENT;
    }

    result = w25q64_nor_wait_ready(nor, 0U);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    result = w25q64_nor_write_enable(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }

    header[0] = W25Q64_NOR_CMD_PAGE_PROGRAM;
    header[1] = (uint8_t)(address >> 16);
    header[2] = (uint8_t)(address >> 8);
    header[3] = (uint8_t)address;
    result = w25q64_nor_select(nor, true);
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, header, NULL, sizeof(header));
    }
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, source, NULL, length);
    }
    result = w25q64_nor_finish_transaction(nor, result);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    return w25q64_nor_wait_ready(nor, 0U);
}

int w25q64_nor_program(struct w25q64_nor *nor,
                        uint32_t address,
                        const void *data,
                        size_t length)
{
    const uint8_t *source = (const uint8_t *)data;
    size_t remaining = length;
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    if (length != 0U && data == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }
    if (!w25q64_nor_range_valid(address, length)) {
        return W25Q64_NOR_ERR_RANGE;
    }
    while (remaining != 0U) {
        size_t page_offset = address % W25Q64_NOR_PAGE_SIZE;
        size_t page_remaining = W25Q64_NOR_PAGE_SIZE - page_offset;
        size_t chunk = remaining < page_remaining ? remaining : page_remaining;

        result = w25q64_nor_page_program(nor, address, source, chunk);
        if (result != W25Q64_NOR_OK) {
            return result;
        }
        address += (uint32_t)chunk;
        source += chunk;
        remaining -= chunk;
    }
    return W25Q64_NOR_OK;
}

int w25q64_nor_sector_erase(struct w25q64_nor *nor, uint32_t address)
{
    uint8_t header[4];
    int result;

    result = w25q64_nor_require_initialized(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    if (address >= W25Q64_NOR_CAPACITY_BYTES) {
        return W25Q64_NOR_ERR_RANGE;
    }
    if ((address % W25Q64_NOR_SECTOR_SIZE) != 0U) {
        return W25Q64_NOR_ERR_ALIGNMENT;
    }

    result = w25q64_nor_wait_ready(nor, 0U);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    result = w25q64_nor_write_enable(nor);
    if (result != W25Q64_NOR_OK) {
        return result;
    }

    header[0] = W25Q64_NOR_CMD_SECTOR_ERASE_4K;
    header[1] = (uint8_t)(address >> 16);
    header[2] = (uint8_t)(address >> 8);
    header[3] = (uint8_t)address;
    result = w25q64_nor_select(nor, true);
    if (result == W25Q64_NOR_OK) {
        result = w25q64_nor_transfer(nor, header, NULL, sizeof(header));
    }
    result = w25q64_nor_finish_transaction(nor, result);
    if (result != W25Q64_NOR_OK) {
        return result;
    }
    return w25q64_nor_wait_ready(nor, 0U);
}

static int w25q64_nor_region_valid(
    const struct w25q64_nor_layout_region *region)
{
    uint64_t end_address;

    if (region == NULL || region->sector_count == 0U ||
        (region->start_address % W25Q64_NOR_SECTOR_SIZE) != 0U) {
        return 0;
    }
    end_address = (uint64_t)region->start_address +
                  (uint64_t)region->sector_count * W25Q64_NOR_SECTOR_SIZE;
    return end_address <= W25Q64_NOR_CAPACITY_BYTES;
}

static int w25q64_nor_regions_overlap(
    const struct w25q64_nor_layout_region *left,
    const struct w25q64_nor_layout_region *right)
{
    uint64_t left_end = (uint64_t)left->start_address +
                        (uint64_t)left->sector_count * W25Q64_NOR_SECTOR_SIZE;
    uint64_t right_end = (uint64_t)right->start_address +
                         (uint64_t)right->sector_count * W25Q64_NOR_SECTOR_SIZE;

    return (uint64_t)left->start_address < right_end &&
           (uint64_t)right->start_address < left_end;
}

int w25q64_nor_layout_default(struct w25q64_nor_layout *layout)
{
    if (layout == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }

    layout->superblock.start_address =
        W25Q64_NOR_LAYOUT_SUPERBLOCK_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    layout->superblock.sector_count = W25Q64_NOR_LAYOUT_SUPERBLOCK_SECTOR_COUNT;
    layout->command_journal.start_address =
        W25Q64_NOR_LAYOUT_COMMAND_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    layout->command_journal.sector_count =
        W25Q64_NOR_LAYOUT_COMMAND_SECTOR_COUNT;
    layout->checkpoint.start_address =
        W25Q64_NOR_LAYOUT_CHECKPOINT_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    layout->checkpoint.sector_count =
        W25Q64_NOR_LAYOUT_CHECKPOINT_SECTOR_COUNT;
    layout->event_journal.start_address =
        W25Q64_NOR_LAYOUT_EVENT_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    layout->event_journal.sector_count =
        W25Q64_NOR_LAYOUT_EVENT_SECTOR_COUNT;
    return W25Q64_NOR_OK;
}

int w25q64_nor_layout_validate(const struct w25q64_nor_layout *layout)
{
    const struct w25q64_nor_layout_region *regions[4];
    size_t index;
    size_t other;

    if (layout == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }
    regions[0] = &layout->superblock;
    regions[1] = &layout->command_journal;
    regions[2] = &layout->checkpoint;
    regions[3] = &layout->event_journal;
    for (index = 0U; index < 4U; ++index) {
        if (!w25q64_nor_region_valid(regions[index])) {
            return W25Q64_NOR_ERR_RANGE;
        }
        for (other = index + 1U; other < 4U; ++other) {
            if (w25q64_nor_regions_overlap(regions[index], regions[other])) {
                return W25Q64_NOR_ERR_ALIGNMENT;
            }
        }
    }
    return W25Q64_NOR_OK;
}

size_t w25q64_nor_layout_region_slot_count(
    const struct w25q64_nor_layout_region *region,
    size_t record_size)
{
    size_t slots_per_sector;

    if (!w25q64_nor_region_valid(region) || record_size == 0U ||
        record_size > W25Q64_NOR_SECTOR_SIZE) {
        return 0U;
    }
    slots_per_sector = W25Q64_NOR_SECTOR_SIZE / record_size;
    return (size_t)region->sector_count * slots_per_sector;
}

int w25q64_nor_layout_record_address(
    const struct w25q64_nor_layout_region *region,
    size_t record_size,
    size_t slot_index,
    uint32_t *address)
{
    size_t slots_per_sector;
    size_t slot_count;
    size_t sector_index;
    size_t slot_in_sector;
    uint64_t computed;

    if (address == NULL) {
        return W25Q64_NOR_ERR_INVALID_ARGUMENT;
    }
    slot_count = w25q64_nor_layout_region_slot_count(region, record_size);
    if (slot_count == 0U || slot_index >= slot_count) {
        return W25Q64_NOR_ERR_RANGE;
    }

    slots_per_sector = W25Q64_NOR_SECTOR_SIZE / record_size;
    sector_index = slot_index / slots_per_sector;
    slot_in_sector = slot_index % slots_per_sector;
    computed = (uint64_t)region->start_address +
               (uint64_t)sector_index * W25Q64_NOR_SECTOR_SIZE +
               (uint64_t)slot_in_sector * record_size;
    if (computed > UINT32_MAX ||
        computed + record_size > W25Q64_NOR_CAPACITY_BYTES) {
        return W25Q64_NOR_ERR_RANGE;
    }
    *address = (uint32_t)computed;
    return W25Q64_NOR_OK;
}