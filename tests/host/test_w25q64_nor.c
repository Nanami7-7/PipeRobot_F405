/**
 * @file test_w25q64_nor.c
 * @brief Host-side tests for the callback-based W25Q64 driver and layout.
 */
#include "w25q64_nor.h"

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

enum fake_mode {
    FAKE_MODE_NONE = 0,
    FAKE_MODE_READ,
    FAKE_MODE_PROGRAM,
};

struct fake_nor_bus {
    uint8_t memory[W25Q64_NOR_CAPACITY_BYTES];
    uint32_t now_ms;
    uint32_t busy_until_ms;
    uint32_t address;
    uint8_t command;
    enum fake_mode mode;
    bool selected;
    bool write_enable_latch;
    bool fail_next_transfer;
    unsigned program_transactions;
    unsigned erase_transactions;
};

static void fake_init(struct fake_nor_bus *fake)
{
    memset(fake, 0, sizeof(*fake));
    memset(fake->memory, UINT8_C(0xFF), sizeof(fake->memory));
}

static bool fake_is_busy(const struct fake_nor_bus *fake)
{
    return fake->now_ms < fake->busy_until_ms;
}

static uint8_t fake_status(const struct fake_nor_bus *fake)
{
    uint8_t status = 0U;
    if (fake_is_busy(fake)) {
        status |= W25Q64_NOR_STATUS_WIP_MASK;
    }
    if (fake->write_enable_latch) {
        status |= W25Q64_NOR_STATUS_WEL_MASK;
    }
    return status;
}

static int fake_chip_select(void *context, bool asserted)
{
    struct fake_nor_bus *fake = (struct fake_nor_bus *)context;

    if (fake == NULL) {
        return -1;
    }
    fake->selected = asserted;
    if (asserted) {
        fake->command = 0U;
        fake->mode = FAKE_MODE_NONE;
    } else {
        fake->command = 0U;
        fake->mode = FAKE_MODE_NONE;
    }
    return 0;
}

static int fake_transfer(void *context,
                         const uint8_t *tx,
                         uint8_t *rx,
                         size_t length)
{
    struct fake_nor_bus *fake = (struct fake_nor_bus *)context;
    size_t index;

    if (fake == NULL || !fake->selected || tx == NULL || length == 0U) {
        return -1;
    }
    if (fake->fail_next_transfer) {
        fake->fail_next_transfer = false;
        return -1;
    }
    if (rx != NULL) {
        memset(rx, 0, length);
    }

    if (fake->command == 0U) {
        fake->command = tx[0];
        switch (fake->command) {
        case W25Q64_NOR_CMD_WRITE_ENABLE:
            if (length != 1U || fake_is_busy(fake)) {
                return -1;
            }
            fake->write_enable_latch = true;
            return 0;
        case W25Q64_NOR_CMD_READ_STATUS_1:
            if (length < 2U || rx == NULL) {
                return -1;
            }
            rx[1] = fake_status(fake);
            return 0;
        case W25Q64_NOR_CMD_JEDEC_ID:
            if (length < 4U || rx == NULL) {
                return -1;
            }
            rx[1] = W25Q64_NOR_JEDEC_MANUFACTURER;
            rx[2] = W25Q64_NOR_JEDEC_MEMORY_TYPE;
            rx[3] = W25Q64_NOR_JEDEC_CAPACITY;
            return 0;
        case W25Q64_NOR_CMD_READ_DATA:
            if (length != 4U) {
                return -1;
            }
            fake->address = ((uint32_t)tx[1] << 16) |
                            ((uint32_t)tx[2] << 8) | tx[3];
            fake->mode = FAKE_MODE_READ;
            return 0;
        case W25Q64_NOR_CMD_PAGE_PROGRAM:
            if (length != 4U || fake_is_busy(fake) ||
                !fake->write_enable_latch) {
                return -1;
            }
            fake->address = ((uint32_t)tx[1] << 16) |
                            ((uint32_t)tx[2] << 8) | tx[3];
            fake->mode = FAKE_MODE_PROGRAM;
            ++fake->program_transactions;
            return 0;
        case W25Q64_NOR_CMD_SECTOR_ERASE_4K:
            if (length != 4U || fake_is_busy(fake) ||
                !fake->write_enable_latch ||
                (fake->address & (W25Q64_NOR_SECTOR_SIZE - 1U)) != 0U) {
                /* The address check is performed after decoding below. */
            }
            fake->address = ((uint32_t)tx[1] << 16) |
                            ((uint32_t)tx[2] << 8) | tx[3];
            if (length != 4U || fake_is_busy(fake) ||
                !fake->write_enable_latch ||
                fake->address >= W25Q64_NOR_CAPACITY_BYTES ||
                (fake->address % W25Q64_NOR_SECTOR_SIZE) != 0U) {
                return -1;
            }
            memset(&fake->memory[fake->address], UINT8_C(0xFF),
                   W25Q64_NOR_SECTOR_SIZE);
            fake->write_enable_latch = false;
            fake->busy_until_ms = fake->now_ms + 4U;
            ++fake->erase_transactions;
            return 0;
        default:
            return -1;
        }
    }

    if (fake->command == W25Q64_NOR_CMD_READ_DATA &&
        fake->mode == FAKE_MODE_READ) {
        if (rx == NULL || fake->address + length > W25Q64_NOR_CAPACITY_BYTES) {
            return -1;
        }
        for (index = 0U; index < length; ++index) {
            rx[index] = fake->memory[fake->address++];
        }
        return 0;
    }

    if (fake->command == W25Q64_NOR_CMD_PAGE_PROGRAM &&
        fake->mode == FAKE_MODE_PROGRAM) {
        if (fake->address + length > W25Q64_NOR_CAPACITY_BYTES) {
            return -1;
        }
        for (index = 0U; index < length; ++index) {
            fake->memory[fake->address++] &= tx[index];
        }
        fake->write_enable_latch = false;
        fake->busy_until_ms = fake->now_ms + 2U;
        return 0;
    }

    return -1;
}

static uint32_t fake_now_ms(void *context)
{
    struct fake_nor_bus *fake = (struct fake_nor_bus *)context;
    return fake == NULL ? 0U : fake->now_ms;
}

static void fake_delay_ms(void *context, uint32_t delay_ms)
{
    struct fake_nor_bus *fake = (struct fake_nor_bus *)context;
    if (fake != NULL) {
        fake->now_ms += delay_ms;
    }
}

static int make_nor(struct fake_nor_bus *fake,
                    struct w25q64_nor *nor,
                    uint32_t timeout_ms)
{
    const struct w25q64_nor_config config = {
        .bus = {
            .context = fake,
            .chip_select = fake_chip_select,
            .transfer = fake_transfer,
            .now_ms = fake_now_ms,
            .delay_ms = fake_delay_ms,
        },
        .operation_timeout_ms = timeout_ms,
        .poll_interval_ms = 1U,
    };
    return w25q64_nor_init(nor, &config);
}

static int test_jedec_status_and_validation(void)
{
    static struct fake_nor_bus fake;
    struct w25q64_nor nor;
    uint8_t id[3] = {0U, 0U, 0U};
    uint8_t status = 0U;

    fake_init(&fake);
    CHECK(make_nor(&fake, &nor, 10U) == W25Q64_NOR_OK);
    CHECK(w25q64_nor_read_jedec_id(&nor, id) == W25Q64_NOR_OK);
    CHECK(id[0] == UINT8_C(0xEF) && id[1] == UINT8_C(0x40) &&
          id[2] == UINT8_C(0x17));
    CHECK(w25q64_nor_is_expected_jedec_id(id));
    CHECK(w25q64_nor_read_status(&nor, &status) == W25Q64_NOR_OK);
    CHECK(status == 0U);
    CHECK(w25q64_nor_write_enable(&nor) == W25Q64_NOR_OK);
    CHECK(w25q64_nor_read_status(&nor, &status) == W25Q64_NOR_OK);
    CHECK((status & W25Q64_NOR_STATUS_WEL_MASK) != 0U);
    w25q64_nor_deinit(&nor);
    CHECK(w25q64_nor_read_status(&nor, &status) ==
          W25Q64_NOR_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_read_and_page_boundary_split(void)
{
    static struct fake_nor_bus fake;
    struct w25q64_nor nor;
    uint8_t source[20];
    uint8_t destination[20];
    size_t index;

    fake_init(&fake);
    CHECK(make_nor(&fake, &nor, 20U) == W25Q64_NOR_OK);
    for (index = 0U; index < sizeof(source); ++index) {
        source[index] = (uint8_t)(index + 1U);
    }
    CHECK(w25q64_nor_program(&nor, UINT32_C(255), source, sizeof(source)) ==
          W25Q64_NOR_OK);
    CHECK(fake.program_transactions == 2U);
    memset(destination, 0, sizeof(destination));
    CHECK(w25q64_nor_read(&nor, UINT32_C(255), destination,
                          sizeof(destination)) == W25Q64_NOR_OK);
    CHECK(memcmp(source, destination, sizeof(source)) == 0);
    CHECK(w25q64_nor_page_program(&nor, UINT32_C(255), source, 2U) ==
          W25Q64_NOR_ERR_ALIGNMENT);
    CHECK(w25q64_nor_read(&nor, W25Q64_NOR_CAPACITY_BYTES - 1U,
                          destination, 2U) == W25Q64_NOR_ERR_RANGE);
    CHECK(w25q64_nor_read(&nor, W25Q64_NOR_CAPACITY_BYTES,
                          NULL, 0U) == W25Q64_NOR_OK);
    return 0;
}

static int test_sector_erase_and_timeout(void)
{
    static struct fake_nor_bus fake;
    struct w25q64_nor nor;
    uint8_t data[32];
    uint8_t erased[32];
    size_t index;

    fake_init(&fake);
    CHECK(make_nor(&fake, &nor, 20U) == W25Q64_NOR_OK);
    memset(data, 0U, sizeof(data));
    CHECK(w25q64_nor_program(&nor, W25Q64_NOR_SECTOR_SIZE * 2U,
                             data, sizeof(data)) == W25Q64_NOR_OK);
    CHECK(w25q64_nor_sector_erase(&nor, W25Q64_NOR_SECTOR_SIZE * 2U) ==
          W25Q64_NOR_OK);
    memset(erased, UINT8_C(0xFF), sizeof(erased));
    CHECK(w25q64_nor_read(&nor, W25Q64_NOR_SECTOR_SIZE * 2U, data,
                          sizeof(data)) == W25Q64_NOR_OK);
    CHECK(memcmp(data, erased, sizeof(data)) == 0);
    CHECK(fake.erase_transactions == 1U);
    CHECK(w25q64_nor_sector_erase(&nor, 1U) == W25Q64_NOR_ERR_ALIGNMENT);
    CHECK(w25q64_nor_sector_erase(&nor, W25Q64_NOR_CAPACITY_BYTES) ==
          W25Q64_NOR_ERR_RANGE);

    for (index = 0U; index < sizeof(data); ++index) {
        data[index] = (uint8_t)index;
    }
    fake.busy_until_ms = fake.now_ms + 100U;
    CHECK(w25q64_nor_wait_ready(&nor, 5U) == W25Q64_NOR_ERR_TIMEOUT);
    return 0;
}

static int test_layout_is_sector_aware(void)
{
    struct w25q64_nor_layout layout;
    struct w25q64_nor_layout invalid;
    uint32_t address0 = 0U;
    uint32_t address_next_sector = 0U;
    size_t slots;

    CHECK(w25q64_nor_layout_default(&layout) == W25Q64_NOR_OK);
    CHECK(w25q64_nor_layout_validate(&layout) == W25Q64_NOR_OK);
    CHECK(layout.superblock.start_address == 0U);
    CHECK(layout.command_journal.start_address == W25Q64_NOR_SECTOR_SIZE);
    CHECK(layout.checkpoint.start_address == 129U * W25Q64_NOR_SECTOR_SIZE);
    CHECK(layout.event_journal.start_address == 137U * W25Q64_NOR_SECTOR_SIZE);
    CHECK(W25Q64_NOR_LAYOUT_RESERVED_END_SECTOR == 265U);

    slots = w25q64_nor_layout_region_slot_count(&layout.command_journal, 512U);
    CHECK(slots == 128U * 8U);
    CHECK(w25q64_nor_layout_record_address(&layout.command_journal, 512U,
                                           0U, &address0) == W25Q64_NOR_OK);
    CHECK(address0 == layout.command_journal.start_address);
    CHECK(w25q64_nor_layout_record_address(&layout.command_journal, 512U,
                                           8U, &address_next_sector) ==
          W25Q64_NOR_OK);
    CHECK(address_next_sector ==
          layout.command_journal.start_address + W25Q64_NOR_SECTOR_SIZE);
    CHECK(w25q64_nor_layout_record_address(&layout.command_journal, 512U,
                                           slots, &address0) ==
          W25Q64_NOR_ERR_RANGE);
    CHECK(w25q64_nor_layout_region_slot_count(&layout.command_journal,
                                              W25Q64_NOR_SECTOR_SIZE + 1U) ==
          0U);

    invalid = layout;
    invalid.checkpoint.start_address = invalid.command_journal.start_address;
    CHECK(w25q64_nor_layout_validate(&invalid) ==
          W25Q64_NOR_ERR_ALIGNMENT);
    invalid = layout;
    invalid.event_journal.start_address = W25Q64_NOR_CAPACITY_BYTES;
    CHECK(w25q64_nor_layout_validate(&invalid) == W25Q64_NOR_ERR_RANGE);
    return 0;
}

static int test_callback_failure_is_reported(void)
{
    static struct fake_nor_bus fake;
    struct w25q64_nor nor;
    uint8_t data = 0xA5U;

    fake_init(&fake);
    CHECK(make_nor(&fake, &nor, 20U) == W25Q64_NOR_OK);
    fake.fail_next_transfer = true;
    CHECK(w25q64_nor_read(&nor, 0U, &data, 1U) == W25Q64_NOR_ERR_IO);
    return 0;
}

int main(void)
{
    CHECK(test_jedec_status_and_validation() == 0);
    CHECK(test_read_and_page_boundary_split() == 0);
    CHECK(test_sector_erase_and_timeout() == 0);
    CHECK(test_layout_is_sector_aware() == 0);
    CHECK(test_callback_failure_is_reported() == 0);
    puts("w25q64_nor: PASS");
    return 0;
}