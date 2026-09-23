#include <stdio.h>
#include <string.h>
#include "modbus_bus.h"
#include "test_support.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
    return 1; } } while (0)

extern unsigned fake_modbus_created, fake_modbus_freed, fake_modbus_closed;
extern unsigned fake_modbus_set_slave_calls, fake_modbus_read_calls;
extern unsigned fake_modbus_response_timeout_us, fake_modbus_byte_timeout_us;
void fake_modbus_reset(void);

int main(void)
{
    struct modbus_bus bus = {0};
    modbus_t *original_ctx;
    SemaphoreHandle_t original_mutex;
    uint16_t value = 0xBEEFU;

    fake_freertos_reset();
    fake_modbus_reset();
    fake_scheduler_running = 1;
    CHECK(modbus_bus_init(&bus, "host-rs485", 19200, 'N', 8, 1) == MODBUS_BUS_OK);
    CHECK(modbus_bus_is_initialized(&bus));
    CHECK(fake_modbus_created == 1U);
    CHECK(fake_modbus_response_timeout_us == 500000U);
    CHECK(fake_modbus_byte_timeout_us == 5000U);
    original_ctx = bus.ctx;
    original_mutex = bus.mutex;

    CHECK(modbus_bus_init(&bus, "replacement", 9600, 'E', 8, 1) == MODBUS_BUS_ERR_BUSY);
    CHECK(bus.ctx == original_ctx && bus.mutex == original_mutex);
    CHECK(fake_modbus_created == 1U && fake_modbus_freed == 0U);

    ((struct fake_semaphore *)bus.mutex)->take_result = pdFALSE;
    CHECK(modbus_bus_read_holding(&bus, 1U, 0U, &value, 1U) == MODBUS_BUS_ERR_TIMEOUT);
    CHECK(fake_last_wait_ticks == MODBUS_BUS_LOCK_TIMEOUT_MS);
    CHECK(fake_modbus_set_slave_calls == 0U && fake_modbus_read_calls == 0U);
    CHECK(value == 0xBEEFU);

    ((struct fake_semaphore *)bus.mutex)->take_result = pdTRUE;
    CHECK(modbus_bus_read_holding(&bus, 2U, 0U, &value, 1U) == MODBUS_BUS_OK);
    CHECK(fake_last_wait_ticks == MODBUS_BUS_LOCK_TIMEOUT_MS);
    CHECK(fake_modbus_set_slave_calls == 1U && fake_modbus_read_calls == 1U);
    CHECK(value == 0x1234U);

    CHECK(modbus_bus_deinit(&bus) == MODBUS_BUS_OK);
    CHECK(!modbus_bus_is_initialized(&bus));
    CHECK(bus.ctx == NULL && bus.mutex == NULL);
    CHECK(fake_modbus_closed == 1U && fake_modbus_freed == 1U);
    CHECK(fake_mutex_deleted == 1U);

    CHECK(modbus_bus_init(&bus, "host-rs485", 19200, 'N', 8, 1) == MODBUS_BUS_OK);
    CHECK(modbus_bus_is_initialized(&bus));
    CHECK(fake_modbus_created == 2U);
    CHECK(modbus_bus_deinit(&bus) == MODBUS_BUS_OK);
    CHECK(fake_modbus_closed == 2U && fake_modbus_freed == 2U);
    puts("modbus bus host tests passed");
    return 0;
}
