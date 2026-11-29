/**
 * @file diagnostics_w25q64_storage.c
 * @brief Diagnostics 固定槽 journal 的 W25Q64 存储适配器。
 */
#include "diagnostics_w25q64_storage.h"

#include <stddef.h>
#include <string.h>

_Static_assert(DIAGNOSTICS_STORAGE_SLOT_SIZE <= W25Q64_NOR_SECTOR_SIZE,
              "Diagnostics record must fit in one W25Q64 sector");
_Static_assert(DIAGNOSTICS_W25Q64_BANK_SECTORS ==
                   DIAGNOSTICS_STORAGE_SLOT_COUNT,
               "Diagnostics V2 bank must contain one sector per slot");
_Static_assert(DIAGNOSTICS_W25Q64_V2_START_SECTOR ==
                   DIAGNOSTICS_W25Q64_LEGACY_START_SECTOR +
                       DIAGNOSTICS_W25Q64_BANK_SECTORS,
               "Diagnostics V2 bank must follow the legacy bank");
_Static_assert(DIAGNOSTICS_W25Q64_V2_START_SECTOR +
                       DIAGNOSTICS_W25Q64_BANK_SECTORS <=
                   W25Q64_NOR_LAYOUT_RESERVED_END_SECTOR,
               "Diagnostics banks must fit in the reserved NOR layout");

static int adapter_ready(const struct diagnostics_w25q64_storage *adapter)
{
    return adapter != NULL && adapter->initialized != 0U &&
           adapter->nor != NULL;
}

static int logical_range_valid(const struct diagnostics_w25q64_storage *adapter,
                              uint32_t address,
                              size_t length)
{
    uint64_t end;
    uint64_t logical_capacity;

    if (!adapter_ready(adapter)) {
        return 0;
    }
    logical_capacity = (uint64_t)DIAGNOSTICS_STORAGE_SLOT_COUNT *
                       (uint64_t)DIAGNOSTICS_STORAGE_SLOT_SIZE;
    end = (uint64_t)address + (uint64_t)length;
    return end <= logical_capacity;
}

static int logical_to_physical(const struct diagnostics_w25q64_storage *adapter,
                               uint32_t logical_address,
                               size_t length,
                               uint32_t *physical_address,
                               size_t *chunk_length)
{
    uint32_t slot;
    uint32_t offset;
    size_t remaining_in_slot;

    if (physical_address == NULL || chunk_length == NULL ||
        !logical_range_valid(adapter, logical_address, length)) {
        return DIAGNOSTICS_ERR_RANGE;
    }
    if (length == 0U) {
        *physical_address = adapter->region_start_address;
        *chunk_length = 0U;
        return DIAGNOSTICS_OK;
    }

    slot = logical_address / (uint32_t)DIAGNOSTICS_STORAGE_SLOT_SIZE;
    offset = logical_address % (uint32_t)DIAGNOSTICS_STORAGE_SLOT_SIZE;
    if (slot >= adapter->region_sector_count) {
        return DIAGNOSTICS_ERR_RANGE;
    }
    remaining_in_slot = DIAGNOSTICS_STORAGE_SLOT_SIZE - (size_t)offset;
    *physical_address = adapter->region_start_address +
                        slot * W25Q64_NOR_SECTOR_SIZE + offset;
    *chunk_length = length < remaining_in_slot ? length : remaining_in_slot;
    return DIAGNOSTICS_OK;
}

static int storage_read(void *context,
                        uint32_t address,
                        void *data,
                        size_t length)
{
    struct diagnostics_w25q64_storage *adapter =
        (struct diagnostics_w25q64_storage *)context;
    uint8_t *destination = (uint8_t *)data;

    if ((data == NULL && length != 0U) ||
        !logical_range_valid(adapter, address, length)) {
        return DIAGNOSTICS_ERR_RANGE;
    }

    if (length == DIAGNOSTICS_STORAGE_SLOT_SIZE &&
        (address % DIAGNOSTICS_STORAGE_SLOT_SIZE) == 0U &&
        logical_range_valid(adapter, address, length)) {
        struct diagnostics_storage_record legacy_record;
        struct diagnostics_state decoded;
        uint32_t physical_address;
        size_t chunk;
        uint32_t slot = address / (uint32_t)DIAGNOSTICS_STORAGE_SLOT_SIZE;
        int ret = logical_to_physical(adapter, address, length,
                                      &physical_address, &chunk);

        if (ret != DIAGNOSTICS_OK || chunk != length) {
            return DIAGNOSTICS_ERR_RANGE;
        }
        if (w25q64_nor_read(adapter->nor, physical_address,
                            destination, length) != W25Q64_NOR_OK) {
            return DIAGNOSTICS_ERR_STORAGE;
        }
        if (diagnostics_decode_record(
                (const struct diagnostics_storage_record *)destination,
                &decoded) == DIAGNOSTICS_OK) {
            return DIAGNOSTICS_OK;
        }

        /* Earlier firmware placed V2 records in the V1-reserved bank.
         * Read those records as a fallback, but never write or erase there. */
        if (w25q64_nor_read(
                adapter->nor,
                adapter->legacy_start_address +
                    slot * W25Q64_NOR_SECTOR_SIZE,
                &legacy_record, sizeof(legacy_record)) != W25Q64_NOR_OK) {
            return DIAGNOSTICS_ERR_STORAGE;
        }
        if (diagnostics_decode_record(&legacy_record, &decoded) ==
            DIAGNOSTICS_OK) {
            memcpy(destination, &legacy_record, sizeof(legacy_record));
        }
        return DIAGNOSTICS_OK;
    }

    while (length != 0U) {
        uint32_t physical_address;
        size_t chunk;
        int ret = logical_to_physical(adapter, address, length,
                                      &physical_address, &chunk);
        if (ret != DIAGNOSTICS_OK) {
            return ret;
        }
        ret = w25q64_nor_read(adapter->nor, physical_address,
                               destination, chunk);
        if (ret != W25Q64_NOR_OK) {
            return DIAGNOSTICS_ERR_STORAGE;
        }
        address += (uint32_t)chunk;
        destination += chunk;
        length -= chunk;
    }
    return DIAGNOSTICS_OK;
}

static int storage_write(void *context,
                         uint32_t address,
                         const void *data,
                         size_t length)
{
    struct diagnostics_w25q64_storage *adapter =
        (struct diagnostics_w25q64_storage *)context;
    const uint8_t *source = (const uint8_t *)data;

    if ((data == NULL && length != 0U) ||
        !logical_range_valid(adapter, address, length)) {
        return DIAGNOSTICS_ERR_RANGE;
    }
    while (length != 0U) {
        uint32_t physical_address;
        size_t chunk;
        int ret = logical_to_physical(adapter, address, length,
                                      &physical_address, &chunk);
        if (ret != DIAGNOSTICS_OK) {
            return ret;
        }
        ret = w25q64_nor_program(adapter->nor, physical_address,
                                  source, chunk);
        if (ret != W25Q64_NOR_OK) {
            return DIAGNOSTICS_ERR_STORAGE;
        }
        address += (uint32_t)chunk;
        source += chunk;
        length -= chunk;
    }
    return DIAGNOSTICS_OK;
}

static int storage_erase(void *context,
                         uint32_t address,
                         size_t length)
{
    struct diagnostics_w25q64_storage *adapter =
        (struct diagnostics_w25q64_storage *)context;

    if (length == 0U || (address % DIAGNOSTICS_STORAGE_SLOT_SIZE) != 0U ||
        (length % DIAGNOSTICS_STORAGE_SLOT_SIZE) != 0U ||
        !logical_range_valid(adapter, address, length)) {
        return DIAGNOSTICS_ERR_RANGE;
    }
    while (length != 0U) {
        uint32_t physical_address;
        size_t chunk;
        uint32_t sector_address;
        int ret = logical_to_physical(adapter, address, length,
                                      &physical_address, &chunk);
        if (ret != DIAGNOSTICS_OK) {
            return ret;
        }
        (void)chunk;
        sector_address = physical_address -
                         (physical_address % W25Q64_NOR_SECTOR_SIZE);
        ret = w25q64_nor_sector_erase(adapter->nor, sector_address);
        if (ret != W25Q64_NOR_OK) {
            return DIAGNOSTICS_ERR_STORAGE;
        }
        address += (uint32_t)chunk;
        length -= chunk;
    }
    return DIAGNOSTICS_OK;
}

/* V1 slots each occupy one old-bank sector. Never derive offsets from the
 * current record/state sizeof, and never expose write/erase for this bank. */
static int storage_read_legacy(void *context, uint32_t slot, void *data, size_t length)
{
    struct diagnostics_w25q64_storage *adapter = context;
    if (!adapter_ready(adapter) || data == NULL ||
        slot >= DIAGNOSTICS_STORAGE_SLOT_COUNT || length != DIAGNOSTICS_LEGACY_SLOT_SIZE)
        return DIAGNOSTICS_ERR_RANGE;
    return w25q64_nor_read(adapter->nor,
        adapter->legacy_start_address + slot * W25Q64_NOR_SECTOR_SIZE,
        data, length) == W25Q64_NOR_OK ? DIAGNOSTICS_OK : DIAGNOSTICS_ERR_STORAGE;
}

static const struct diagnostics_storage_ops STORAGE_OPS = {
    storage_read,
    storage_write,
    storage_erase,
    storage_read_legacy,
};

int diagnostics_w25q64_storage_init(
    struct diagnostics_w25q64_storage *adapter,
    struct w25q64_nor *nor,
    const struct w25q64_nor_layout_region *region)
{
    uint64_t end_address;
    const uint32_t expected_region_start =
        W25Q64_NOR_LAYOUT_EVENT_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    const uint32_t required_region_sectors =
        DIAGNOSTICS_W25Q64_V2_START_SECTOR +
        DIAGNOSTICS_W25Q64_BANK_SECTORS -
        W25Q64_NOR_LAYOUT_EVENT_START_SECTOR;

    if (adapter == NULL || nor == NULL || region == NULL ||
        !nor->initialized || region->start_address != expected_region_start ||
        region->sector_count < required_region_sectors ||
        (region->start_address % W25Q64_NOR_SECTOR_SIZE) != 0U) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    end_address = (uint64_t)region->start_address +
                  (uint64_t)region->sector_count * W25Q64_NOR_SECTOR_SIZE;
    if (end_address > W25Q64_NOR_CAPACITY_BYTES) {
        return DIAGNOSTICS_ERR_RANGE;
    }

    memset(adapter, 0, sizeof(*adapter));
    adapter->nor = nor;
    adapter->legacy_start_address =
        DIAGNOSTICS_W25Q64_LEGACY_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    adapter->region_start_address =
        DIAGNOSTICS_W25Q64_V2_START_SECTOR * W25Q64_NOR_SECTOR_SIZE;
    adapter->region_sector_count = DIAGNOSTICS_W25Q64_BANK_SECTORS;
    adapter->initialized = 1U;
    return DIAGNOSTICS_OK;
}

void diagnostics_w25q64_storage_deinit(
    struct diagnostics_w25q64_storage *adapter)
{
    if (adapter != NULL) {
        adapter->initialized = 0U;
        adapter->nor = NULL;
    }
}

int diagnostics_w25q64_storage_bind(
    struct diagnostics_storage *storage,
    struct diagnostics_w25q64_storage *adapter)
{
    if (storage == NULL || !adapter_ready(adapter)) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    storage->ops = &STORAGE_OPS;
    storage->context = adapter;
    storage->capacity = DIAGNOSTICS_STORAGE_REQUIRED_SIZE;
    return DIAGNOSTICS_OK;
}
