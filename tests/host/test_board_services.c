#include "board_services.h"

#include <stdio.h>
#include <string.h>

#define CHECK(expression) do { \
    if (!(expression)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expression); \
        return 1; \
    } \
} while (0)

struct fake_flash {
    uint8_t bytes[DIAGNOSTICS_STORAGE_REQUIRED_SIZE];
    size_t read_calls;
    size_t write_calls;
    size_t erase_calls;
    int fail_first_read;
    int fail_first_erase;
};

static uint32_t g_tick;
static unsigned g_capture_calls;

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
    (void)state;
}

/* Keep the board-level test independent of RCC and STM32 register addresses. */
int stm32_reset_capture_capture(struct stm32_reset_capture *capture)
{
    memset(capture, 0, sizeof(*capture));
    capture->raw_rcc_flags = HOST_RESET_FLAG_SOFTWARE;
    capture->mapped_host_flags = HOST_RESET_FLAG_SOFTWARE;
    capture->cause = HOST_RESET_CAUSE_SOFTWARE;
    capture->captured = true;
    capture->cleared = true;
    ++g_capture_calls;
    return STM32_RESET_CAPTURE_OK;
}

static int fake_read(void *context,
                     uint32_t address,
                     void *data,
                     size_t length)
{
    struct fake_flash *flash = (struct fake_flash *)context;

    ++flash->read_calls;
    if ((flash->fail_first_read && flash->read_calls == 1U) ||
        (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memcpy(data, &flash->bytes[address], length);
    return 0;
}

static int fake_write(void *context,
                      uint32_t address,
                      const void *data,
                      size_t length)
{
    struct fake_flash *flash = (struct fake_flash *)context;
    const uint8_t *source = (const uint8_t *)data;
    size_t index;

    ++flash->write_calls;
    if ((size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    for (index = 0U; index < length; ++index) {
        flash->bytes[address + index] &= source[index];
    }
    return 0;
}

static int fake_erase(void *context, uint32_t address, size_t length)
{
    struct fake_flash *flash = (struct fake_flash *)context;

    ++flash->erase_calls;
    if (flash->fail_first_erase && flash->erase_calls == 1U) {
        return -1;
    }
    if ((size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memset(&flash->bytes[address], UINT8_C(0xFF), length);
    return 0;
}

static const struct diagnostics_storage_ops g_fake_ops = {
    fake_read,
    fake_write,
    fake_erase,
    NULL
};

static struct diagnostics_storage make_storage(struct fake_flash *flash)
{
    struct diagnostics_storage storage;

    storage.ops = &g_fake_ops;
    storage.context = flash;
    storage.capacity = sizeof(flash->bytes);
    return storage;
}

static void reset_fixture(struct fake_flash *flash)
{
    struct board_services *services = board_services_instance();

    memset(flash, 0, sizeof(*flash));
    memset(flash->bytes, UINT8_C(0xFF), sizeof(flash->bytes));
    memset(services, 0, sizeof(*services));
    g_tick = 100U;
    g_capture_calls = 0U;
}

static int prepare_ready_diagnostics(struct fake_flash *flash)
{
    struct board_services *services = board_services_instance();
    struct diagnostics_storage storage = make_storage(flash);

    CHECK(diagnostics_init(&services->diagnostics, &storage) == DIAGNOSTICS_OK);
    services->diagnostics_ready = 1U;
    return 0;
}

static int test_reset_reason_is_exactly_once_per_capture(void)
{
    struct fake_flash flash;
    struct board_services *services = board_services_instance();
    size_t first_erase_count;

    reset_fixture(&flash);
    CHECK(prepare_ready_diagnostics(&flash) == 0);

    CHECK(board_services_capture_reset() == BOARD_SERVICES_OK);
    CHECK(g_capture_calls == 1U);
    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(diagnostics_event_count(&services->diagnostics) == 1U);
    first_erase_count = flash.erase_calls;
    CHECK(first_erase_count == 1U);

    /* The same capture is a one-shot event, even if the caller retries. */
    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(diagnostics_event_count(&services->diagnostics) == 1U);
    CHECK(flash.erase_calls == first_erase_count);

    /* A new capture opens exactly one new persistence opportunity. */
    CHECK(board_services_capture_reset() == BOARD_SERVICES_OK);
    CHECK(g_capture_calls == 2U);
    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(diagnostics_event_count(&services->diagnostics) == 2U);
    CHECK(flash.erase_calls == first_erase_count + 1U);
    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(diagnostics_event_count(&services->diagnostics) == 2U);
    CHECK(flash.erase_calls == first_erase_count + 1U);
    return 0;
}

static int test_recovery_then_reset_reason_is_exactly_once(void)
{
    struct fake_flash flash;
    struct board_services *services = board_services_instance();
    struct diagnostics_storage storage;

    reset_fixture(&flash);
    storage = make_storage(&flash);
    services->diagnostics_storage_iface = storage;
    CHECK(board_services_capture_reset() == BOARD_SERVICES_OK);
    CHECK(g_capture_calls == 1U);
    flash.fail_first_read = 1;

    /* The normal initialization attempt fails before journal recovery begins. */
    CHECK(diagnostics_init_deferred(&services->diagnostics,
                                    &services->diagnostics_storage_iface) !=
          DIAGNOSTICS_OK);
    CHECK(flash.read_calls == 1U);
    CHECK(services->diagnostics_ready == 0U);

    /* Match board_services_init_storage()'s degraded-init state. */
    services->journal_recovery_pending = 1U;
    CHECK(board_services_recover_journal() == BOARD_SERVICES_OK);
    CHECK(services->diagnostics_ready != 0U);
    CHECK(services->journal_recovery_pending == 0U);
    CHECK(services->reset_reason_pending != 0U);
    CHECK(flash.read_calls > DIAGNOSTICS_STORAGE_SLOT_COUNT);

    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(diagnostics_event_count(&services->diagnostics) == 1U);
    CHECK(services->reset_reason_recorded != 0U);
    CHECK(services->reset_reason_pending == 0U);
    {
        size_t erase_count = flash.erase_calls;

        /* A retry after success is idempotent: no duplicate event or write. */
        CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
        CHECK(diagnostics_event_count(&services->diagnostics) == 1U);
        CHECK(flash.erase_calls == erase_count);
    }
    return 0;
}

static int test_reset_reason_storage_failure_is_retryable(void)
{
    struct fake_flash flash;
    struct board_services *services = board_services_instance();

    reset_fixture(&flash);
    CHECK(prepare_ready_diagnostics(&flash) == 0);
    flash.fail_first_erase = 1;

    CHECK(board_services_capture_reset() == BOARD_SERVICES_OK);
    CHECK(board_services_persist_reset_reason() ==
          BOARD_SERVICES_ERR_DIAGNOSTICS);
    CHECK(services->diagnostics_ready != 0U);
    CHECK(services->reset_reason_recorded == 0U);
    CHECK(services->reset_reason_pending != 0U);
    CHECK(diagnostics_event_count(&services->diagnostics) == 0U);

    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(services->reset_reason_recorded != 0U);
    CHECK(services->reset_reason_pending == 0U);
    CHECK(diagnostics_event_count(&services->diagnostics) == 1U);
    CHECK(board_services_persist_reset_reason() == BOARD_SERVICES_OK);
    CHECK(diagnostics_event_count(&services->diagnostics) == 1U);
    return 0;
}

int main(void)
{
    CHECK(test_reset_reason_is_exactly_once_per_capture() == 0);
    CHECK(test_recovery_then_reset_reason_is_exactly_once() == 0);
    CHECK(test_reset_reason_storage_failure_is_retryable() == 0);
    puts("board_services exact-once tests: PASS");
    return 0;
}
