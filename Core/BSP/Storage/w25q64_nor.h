/**
 * @file w25q64_nor.h
 * @brief 可移植的 W25Q64 SPI NOR 驱动和扇区感知日志布局基础。
 *
 * 驱动只依赖板级提供的片选、SPI 全双工传输、毫秒时钟和可选延时
 * callback，不包含 STM32 HAL、FreeRTOS 或任何具体 GPIO 引脚映射。
 *
 * 本文件提供的是 W25Q64 的原始 NOR 访问层和安全的扇区布局辅助接口，
 * 不负责诊断记录的序列化、CRC、掉电提交或 Diagnostics 状态管理。
 */
#ifndef W25Q64_NOR_H
#define W25Q64_NOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* W25Q64 的固定几何参数（8 MiB、256-byte page、4 KiB sector）。 */
#define W25Q64_NOR_CAPACITY_BYTES       UINT32_C(0x00800000)
#define W25Q64_NOR_PAGE_SIZE             UINT32_C(256)
#define W25Q64_NOR_SECTOR_SIZE           UINT32_C(4096)
#define W25Q64_NOR_ADDRESS_BYTES         UINT32_C(3)

#define W25Q64_NOR_DEFAULT_TIMEOUT_MS    UINT32_C(1000)
#define W25Q64_NOR_DEFAULT_POLL_MS       UINT32_C(1)

/* JEDEC/SPI command set used by this driver. */
#define W25Q64_NOR_CMD_WRITE_ENABLE     UINT8_C(0x06)
#define W25Q64_NOR_CMD_READ_STATUS_1    UINT8_C(0x05)
#define W25Q64_NOR_CMD_PAGE_PROGRAM    UINT8_C(0x02)
#define W25Q64_NOR_CMD_READ_DATA       UINT8_C(0x03)
#define W25Q64_NOR_CMD_SECTOR_ERASE_4K UINT8_C(0x20)
#define W25Q64_NOR_CMD_JEDEC_ID        UINT8_C(0x9F)

#define W25Q64_NOR_STATUS_WIP_MASK     UINT8_C(0x01)
#define W25Q64_NOR_STATUS_WEL_MASK     UINT8_C(0x02)

/* 常见 W25Q64FV/JV JEDEC ID：厂商 Winbond、系列 64-Mbit。 */
#define W25Q64_NOR_JEDEC_MANUFACTURER  UINT8_C(0xEF)
#define W25Q64_NOR_JEDEC_MEMORY_TYPE   UINT8_C(0x40)
#define W25Q64_NOR_JEDEC_CAPACITY      UINT8_C(0x17)

/*
 * 通过 callback 适配任何 SPI 控制器。
 * chip_select(asserted=true) 表示拉低/选中器件，false 表示释放片选。
 * transfer 在片选保持有效期间可被连续调用；tx/rx 均按 length 传输。
 * callback 返回 0 表示成功，非 0 表示总线故障。
 */
typedef int (*w25q64_nor_chip_select_fn)(void *context, bool asserted);
typedef int (*w25q64_nor_transfer_fn)(void *context,
                                      const uint8_t *tx,
                                      uint8_t *rx,
                                      size_t length);
typedef uint32_t (*w25q64_nor_now_ms_fn)(void *context);
typedef void (*w25q64_nor_delay_ms_fn)(void *context, uint32_t delay_ms);

struct w25q64_nor_bus {
    void *context;
    w25q64_nor_chip_select_fn chip_select;
    w25q64_nor_transfer_fn transfer;
    w25q64_nor_now_ms_fn now_ms;
    w25q64_nor_delay_ms_fn delay_ms; /* 可为 NULL；轮询仍受限于最大次数。 */
};

struct w25q64_nor_config {
    struct w25q64_nor_bus bus;
    uint32_t operation_timeout_ms; /* 0 使用 W25Q64_NOR_DEFAULT_TIMEOUT_MS。 */
    uint32_t poll_interval_ms;     /* 0 使用 W25Q64_NOR_DEFAULT_POLL_MS。 */
};

enum w25q64_nor_result {
    W25Q64_NOR_OK = 0,
    W25Q64_NOR_ERR_INVALID_ARGUMENT = -1,
    W25Q64_NOR_ERR_NOT_INITIALIZED = -2,
    W25Q64_NOR_ERR_IO = -3,
    W25Q64_NOR_ERR_TIMEOUT = -4,
    W25Q64_NOR_ERR_RANGE = -5,
    W25Q64_NOR_ERR_ALIGNMENT = -6,
    W25Q64_NOR_ERR_WRITE_ENABLE = -7,
};

struct w25q64_nor {
    struct w25q64_nor_bus bus;
    uint32_t operation_timeout_ms;
    uint32_t poll_interval_ms;
    bool initialized;
};

int w25q64_nor_init(struct w25q64_nor *nor,
                    const struct w25q64_nor_config *config);
void w25q64_nor_deinit(struct w25q64_nor *nor);

int w25q64_nor_read_jedec_id(struct w25q64_nor *nor,
                             uint8_t jedec_id[3]);
bool w25q64_nor_is_expected_jedec_id(const uint8_t jedec_id[3]);
int w25q64_nor_read_status(struct w25q64_nor *nor, uint8_t *status);
int w25q64_nor_write_enable(struct w25q64_nor *nor);
int w25q64_nor_wait_ready(struct w25q64_nor *nor, uint32_t timeout_ms);

/* 允许 address == CAPACITY_BYTES 的零长度访问；非零访问必须完全在芯片内。 */
int w25q64_nor_read(struct w25q64_nor *nor,
                    uint32_t address,
                    void *data,
                    size_t length);

/* page_program 不跨页；需要跨页时使用 program，驱动会自动切分。 */
int w25q64_nor_page_program(struct w25q64_nor *nor,
                             uint32_t address,
                             const void *data,
                             size_t length);
int w25q64_nor_program(struct w25q64_nor *nor,
                        uint32_t address,
                        const void *data,
                        size_t length);

/* 仅接受 4 KiB 扇区起始地址；不会隐式擦除相邻扇区。 */
int w25q64_nor_sector_erase(struct w25q64_nor *nor, uint32_t address);

/*
 * 默认日志布局：所有 region 均以 4 KiB sector 为单位且不重叠。
 * 记录槽 helper 保证一条固定长度记录不会跨越 sector，便于掉电恢复。
 */
#define W25Q64_NOR_LAYOUT_SUPERBLOCK_START_SECTOR       UINT32_C(0)
#define W25Q64_NOR_LAYOUT_SUPERBLOCK_SECTOR_COUNT       UINT32_C(1)
#define W25Q64_NOR_LAYOUT_COMMAND_START_SECTOR          UINT32_C(1)
#define W25Q64_NOR_LAYOUT_COMMAND_SECTOR_COUNT          UINT32_C(128)
#define W25Q64_NOR_LAYOUT_CHECKPOINT_START_SECTOR       UINT32_C(129)
#define W25Q64_NOR_LAYOUT_CHECKPOINT_SECTOR_COUNT       UINT32_C(8)
#define W25Q64_NOR_LAYOUT_EVENT_START_SECTOR            UINT32_C(137)
#define W25Q64_NOR_LAYOUT_EVENT_SECTOR_COUNT            UINT32_C(128)
#define W25Q64_NOR_LAYOUT_RESERVED_END_SECTOR           UINT32_C(265)

struct w25q64_nor_layout_region {
    uint32_t start_address;
    uint32_t sector_count;
};

struct w25q64_nor_layout {
    struct w25q64_nor_layout_region superblock;
    struct w25q64_nor_layout_region command_journal;
    struct w25q64_nor_layout_region checkpoint;
    struct w25q64_nor_layout_region event_journal;
};

int w25q64_nor_layout_default(struct w25q64_nor_layout *layout);
int w25q64_nor_layout_validate(const struct w25q64_nor_layout *layout);

/* 返回可容纳 record_size 字节固定记录的槽数；0 表示参数无效。 */
size_t w25q64_nor_layout_region_slot_count(
    const struct w25q64_nor_layout_region *region,
    size_t record_size);

/*
 * 计算固定记录槽地址。slot_index 按 sector 内槽、再按 sector 递增。
 * record_size 必须不大于 sector size，且每条记录不会跨 sector。
 */
int w25q64_nor_layout_record_address(
    const struct w25q64_nor_layout_region *region,
    size_t record_size,
    size_t slot_index,
    uint32_t *address);

#ifdef __cplusplus
}
#endif

#endif /* W25Q64_NOR_H */