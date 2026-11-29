/**
 * @file diagnostics_w25q64_storage.h
 * @brief 将 Diagnostics 固定槽 journal 绑定到 W25Q64 扇区。
 *
 * 每个 Diagnostics 槽独占一个 4 KiB NOR 扇区，避免擦除一个槽时破坏
 * 同一扇区内的其他历史记录。该适配器只负责地址映射和 NOR 操作，
 * 不负责板级 SPI/CS/WP/HOLD 配置。
 */
#ifndef DIAGNOSTICS_W25Q64_STORAGE_H
#define DIAGNOSTICS_W25Q64_STORAGE_H

#include <stdint.h>

#include "diagnostics.h"
#include "w25q64_nor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DIAGNOSTICS_W25Q64_LEGACY_START_SECTOR UINT32_C(137)
#define DIAGNOSTICS_W25Q64_V2_START_SECTOR UINT32_C(145)
#define DIAGNOSTICS_W25Q64_BANK_SECTORS UINT32_C(8)

struct diagnostics_w25q64_storage {
    struct w25q64_nor *nor;
    uint32_t region_start_address;
    uint32_t region_sector_count;
    uint32_t legacy_start_address;
    uint8_t initialized;
};

int diagnostics_w25q64_storage_init(
    struct diagnostics_w25q64_storage *adapter,
    struct w25q64_nor *nor,
    const struct w25q64_nor_layout_region *region);

void diagnostics_w25q64_storage_deinit(
    struct diagnostics_w25q64_storage *adapter);

int diagnostics_w25q64_storage_bind(
    struct diagnostics_storage *storage,
    struct diagnostics_w25q64_storage *adapter);

#ifdef __cplusplus
}
#endif

#endif /* DIAGNOSTICS_W25Q64_STORAGE_H */
