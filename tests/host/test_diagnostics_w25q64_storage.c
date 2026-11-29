/**
 * @file test_diagnostics_w25q64_storage.c
 * @brief Cross-check Diagnostics journal address mapping on W25Q64 sectors.
 */
#include "diagnostics_w25q64_storage.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define CHECK(expression)                                                     \
    do {                                                                      \
        if (!(expression)) {                                                  \
            fprintf(stderr, "CHECK failed at %s:%d: %s\n",                  \
                    __FILE__, __LINE__, #expression);                        \
            return 1;                                                         \
        }                                                                       \
    } while (0)

#define FAKE_SECTOR_COUNT 16U
#define FAKE_FLASH_SIZE (FAKE_SECTOR_COUNT * W25Q64_NOR_SECTOR_SIZE)
#define FAKE_FLASH_BASE_ADDRESS \
    (DIAGNOSTICS_W25Q64_LEGACY_START_SECTOR * W25Q64_NOR_SECTOR_SIZE)

enum fake_mode { FAKE_NONE = 0, FAKE_READ, FAKE_PROGRAM };

struct fake_nor_bus {
    uint8_t memory[FAKE_FLASH_SIZE];
    uint32_t now_ms;
    uint32_t busy_until_ms;
    uint32_t address;
    uint8_t command;
    enum fake_mode mode;
    bool selected;
    bool write_enable_latch;
    unsigned erase_count;
    unsigned erase_count_by_sector[FAKE_SECTOR_COUNT];
};

static bool fake_address_to_offset(uint32_t address,
                                   size_t length,
                                   size_t *offset)
{
    size_t relative;

    if (offset == NULL || address < FAKE_FLASH_BASE_ADDRESS) {
        return false;
    }
    relative = (size_t)(address - FAKE_FLASH_BASE_ADDRESS);
    if (relative > FAKE_FLASH_SIZE || length > FAKE_FLASH_SIZE - relative) {
        return false;
    }
    *offset = relative;
    return true;
}

static void put16le(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
}

static void put32le(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
    destination[2] = (uint8_t)(value >> 16);
    destination[3] = (uint8_t)(value >> 24);
}

static void fake_init(struct fake_nor_bus *fake)
{
    memset(fake, 0, sizeof(*fake));
    memset(fake->memory, UINT8_C(0xFF), sizeof(fake->memory));
}

static bool fake_busy(const struct fake_nor_bus *fake)
{
    return fake->now_ms < fake->busy_until_ms;
}

static uint8_t fake_status(const struct fake_nor_bus *fake)
{
    uint8_t status = fake_busy(fake) ? W25Q64_NOR_STATUS_WIP_MASK : 0U;
    return fake->write_enable_latch ?
               (uint8_t)(status | W25Q64_NOR_STATUS_WEL_MASK) : status;
}

static int fake_select(void *context, bool asserted)
{
    struct fake_nor_bus *fake = (struct fake_nor_bus *)context;
    if (fake == NULL) {
        return -1;
    }
    fake->selected = asserted;
    fake->command = 0U;
    fake->mode = FAKE_NONE;
    return 0;
}

static int fake_transfer(void *context,
                         const uint8_t *tx,
                         uint8_t *rx,
                         size_t length)
{
    struct fake_nor_bus *fake = (struct fake_nor_bus *)context;
    size_t index;
    size_t offset;

    if (fake == NULL || !fake->selected || tx == NULL || length == 0U) {
        return -1;
    }
    if (rx != NULL) {
        memset(rx, 0, length);
    }
    if (fake->command == 0U) {
        fake->command = tx[0];
        switch (fake->command) {
        case W25Q64_NOR_CMD_WRITE_ENABLE:
            if (length != 1U || fake_busy(fake)) {
                return -1;
            }
            fake->write_enable_latch = true;
            return 0;
        case W25Q64_NOR_CMD_READ_STATUS_1:
            if (length != 2U || rx == NULL) {
                return -1;
            }
            rx[1] = fake_status(fake);
            return 0;
        case W25Q64_NOR_CMD_READ_DATA:
            if (length != 4U) {
                return -1;
            }
            fake->address = ((uint32_t)tx[1] << 16) |
                            ((uint32_t)tx[2] << 8) | tx[3];
            fake->mode = FAKE_READ;
            return 0;
        case W25Q64_NOR_CMD_PAGE_PROGRAM:
            if (length != 4U || fake_busy(fake) ||
                !fake->write_enable_latch) {
                return -1;
            }
            fake->address = ((uint32_t)tx[1] << 16) |
                            ((uint32_t)tx[2] << 8) | tx[3];
            fake->mode = FAKE_PROGRAM;
            return fake_address_to_offset(fake->address, 0U, &offset) ?
                       0 : -1;
        case W25Q64_NOR_CMD_SECTOR_ERASE_4K:
            if (length != 4U || fake_busy(fake) ||
                !fake->write_enable_latch) {
                return -1;
            }
            fake->address = ((uint32_t)tx[1] << 16) |
                            ((uint32_t)tx[2] << 8) | tx[3];
            if (!fake_address_to_offset(fake->address,
                                        W25Q64_NOR_SECTOR_SIZE, &offset) ||
                (fake->address % W25Q64_NOR_SECTOR_SIZE) != 0U) {
                return -1;
            }
            memset(&fake->memory[offset], UINT8_C(0xFF),
                   W25Q64_NOR_SECTOR_SIZE);
            fake->write_enable_latch = false;
            fake->busy_until_ms = fake->now_ms + 1U;
            ++fake->erase_count;
            ++fake->erase_count_by_sector[
                offset / W25Q64_NOR_SECTOR_SIZE];
            return 0;
        default:
            return -1;
        }
    }

    if (fake->mode == FAKE_READ) {
        if (rx == NULL ||
            !fake_address_to_offset(fake->address, length, &offset)) {
            return -1;
        }
        for (index = 0U; index < length; ++index) {
            rx[index] = fake->memory[offset + index];
        }
        fake->address += (uint32_t)length;
        return 0;
    }
    if (fake->mode == FAKE_PROGRAM) {
        if (!fake_address_to_offset(fake->address, length, &offset)) {
            return -1;
        }
        for (index = 0U; index < length; ++index) {
            fake->memory[offset + index] &= tx[index];
        }
        fake->address += (uint32_t)length;
        fake->write_enable_latch = false;
        fake->busy_until_ms = fake->now_ms + 1U;
        return 0;
    }
    return -1;
}

static uint32_t fake_now(void *context)
{
    return ((struct fake_nor_bus *)context)->now_ms;
}

static void fake_delay(void *context, uint32_t delay_ms)
{
    ((struct fake_nor_bus *)context)->now_ms += delay_ms;
}

static int test_round_trip_and_sector_isolation(void)
{
    struct fake_nor_bus fake;
    struct w25q64_nor nor;
    struct w25q64_nor_config nor_config;
    struct w25q64_nor_layout_region region = {
        FAKE_FLASH_BASE_ADDRESS, W25Q64_NOR_LAYOUT_EVENT_SECTOR_COUNT
    };
    struct diagnostics_w25q64_storage adapter;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics;
    struct diagnostics_motion_command command;
    struct diagnostics_event event;
    struct diagnostics_state state;
    struct diagnostics_event restored_event;

    fake_init(&fake);
    memset(&nor_config, 0, sizeof(nor_config));
    nor_config.bus.context = &fake;
    nor_config.bus.chip_select = fake_select;
    nor_config.bus.transfer = fake_transfer;
    nor_config.bus.now_ms = fake_now;
    nor_config.bus.delay_ms = fake_delay;
    CHECK(w25q64_nor_init(&nor, &nor_config) == W25Q64_NOR_OK);
    CHECK(diagnostics_w25q64_storage_init(&adapter, &nor, &region) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_w25q64_storage_bind(&storage, &adapter) ==
          DIAGNOSTICS_OK);
    CHECK(storage.capacity == DIAGNOSTICS_STORAGE_REQUIRED_SIZE);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);

    memset(&command, 0, sizeof(command));
    command.timestamp_ms = 100U;
    command.axis = 1U;
    command.type = DIAGNOSTICS_MOTION_MOVE_RELATIVE;
    command.position = 1234;
    command.result = 0;
    CHECK(diagnostics_record_motion_command(&diagnostics, &command) ==
          DIAGNOSTICS_OK);

    memset(&event, 0, sizeof(event));
    event.timestamp_ms = 200U;
    event.type = DIAGNOSTICS_EVENT_HOST_DISCONNECT;
    event.axis = DIAGNOSTICS_AXIS_NONE;
    event.code = 0x55U;
    event.detail = -7;
    CHECK(diagnostics_record_event(&diagnostics, &event) == DIAGNOSTICS_OK);
    CHECK(fake.erase_count == 2U);
    CHECK(fake.erase_count_by_sector[0U] == 0U);
    CHECK(fake.erase_count_by_sector[7U] == 0U);
    CHECK(fake.erase_count_by_sector[8U] == 1U);
    CHECK(fake.erase_count_by_sector[9U] == 1U);

    CHECK(diagnostics_get_state(&diagnostics, &state) == DIAGNOSTICS_OK);
    CHECK(state.motion_history_count == 1U);
    CHECK(state.event_history_count == 1U);

    memset(&diagnostics, 0, sizeof(diagnostics));
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_motion_command_count(&diagnostics) == 1U);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &restored_event) ==
          DIAGNOSTICS_OK);
    CHECK(restored_event.type == DIAGNOSTICS_EVENT_HOST_DISCONNECT);
    CHECK(restored_event.code == 0x55U);
    return 0;
}

static int test_reads_old_v2_but_writes_only_new_bank(void)
{
    struct fake_nor_bus fake;
    struct w25q64_nor nor;
    struct w25q64_nor_config nor_config;
    struct w25q64_nor_layout_region region = {
        FAKE_FLASH_BASE_ADDRESS, W25Q64_NOR_LAYOUT_EVENT_SECTOR_COUNT
    };
    struct diagnostics_w25q64_storage adapter;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_event event = {0};
    struct diagnostics_state state;
    struct diagnostics_storage_record old_record;

    fake_init(&fake);
    memset(&old_record, 0, sizeof(old_record));
    put32le(&old_record.bytes[0], DIAGNOSTICS_RECORD_MAGIC);
    put16le(&old_record.bytes[4], DIAGNOSTICS_RECORD_VERSION);
    put16le(&old_record.bytes[6], DIAGNOSTICS_STORAGE_PAYLOAD_SIZE);
    put32le(&old_record.bytes[8], 7U);
    put32le(&old_record.bytes[20], 7U);
    put32le(&old_record.bytes[12], diagnostics_crc32(
        &old_record.bytes[20], DIAGNOSTICS_STORAGE_PAYLOAD_SIZE));
    old_record.bytes[DIAGNOSTICS_RECORD_COMMIT_OFFSET] =
        DIAGNOSTICS_RECORD_COMMIT_VALUE;
    memcpy(fake.memory, &old_record, sizeof(old_record));

    memset(&nor_config, 0, sizeof(nor_config));
    nor_config.bus.context = &fake;
    nor_config.bus.chip_select = fake_select;
    nor_config.bus.transfer = fake_transfer;
    nor_config.bus.now_ms = fake_now;
    nor_config.bus.delay_ms = fake_delay;
    CHECK(w25q64_nor_init(&nor, &nor_config) == W25Q64_NOR_OK);
    CHECK(diagnostics_w25q64_storage_init(&adapter, &nor, &region) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_w25q64_storage_bind(&storage, &adapter) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_state(&diagnostics, &state) == DIAGNOSTICS_OK);
    CHECK(state.sequence == 7U);
    CHECK(fake.erase_count == 0U);

    event.timestamp_ms = 300U;
    event.type = DIAGNOSTICS_EVENT_HOST_DISCONNECT;
    event.axis = DIAGNOSTICS_AXIS_NONE;
    CHECK(diagnostics_record_event(&diagnostics, &event) == DIAGNOSTICS_OK);
    CHECK(memcmp(fake.memory, &old_record, sizeof(old_record)) == 0);
    for (unsigned sector = 0U; sector < DIAGNOSTICS_W25Q64_BANK_SECTORS;
         ++sector) {
        CHECK(fake.erase_count_by_sector[sector] == 0U);
    }
    CHECK(fake.erase_count_by_sector[9U] == 1U);
    return 0;
}

int main(void)
{
    CHECK(test_round_trip_and_sector_isolation() == 0);
    CHECK(test_reads_old_v2_but_writes_only_new_bank() == 0);
    puts("diagnostics_w25q64_storage: PASS");
    return 0;
}
