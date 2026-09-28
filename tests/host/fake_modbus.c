#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "modbus.h"
#include "test_support.h"

unsigned fake_modbus_created;
unsigned fake_modbus_freed;
unsigned fake_modbus_closed;
unsigned fake_modbus_set_slave_calls;
unsigned fake_modbus_read_calls;
unsigned fake_modbus_write_calls;
unsigned fake_modbus_write_registers_calls;
unsigned fake_modbus_flush_calls;
unsigned fake_modbus_response_timeout_us;
unsigned fake_modbus_byte_timeout_us;
int fake_modbus_connect_fails;
int fake_modbus_read_fail;
int fake_modbus_write_fail;
int fake_modbus_write_registers_fail;
int fake_modbus_operation_errno;
int fake_modbus_flush_fail;
int fake_modbus_flush_errno;

void fake_modbus_reset(void)
{
    fake_modbus_created = 0U;
    fake_modbus_freed = 0U;
    fake_modbus_closed = 0U;
    fake_modbus_set_slave_calls = 0U;
    fake_modbus_read_calls = 0U;
    fake_modbus_write_calls = 0U;
    fake_modbus_write_registers_calls = 0U;
    fake_modbus_flush_calls = 0U;
    fake_modbus_response_timeout_us = 0U;
    fake_modbus_byte_timeout_us = 0U;
    fake_modbus_connect_fails = 0;
    fake_modbus_read_fail = 0;
    fake_modbus_write_fail = 0;
    fake_modbus_write_registers_fail = 0;
    fake_modbus_operation_errno = EIO;
    fake_modbus_flush_fail = 0;
    fake_modbus_flush_errno = EIO;
}

modbus_t *modbus_new_st_rtu(const char *device, int baud, char parity, int data_bits, int stop_bits)
{
    (void)device; (void)baud; (void)parity; (void)data_bits; (void)stop_bits;
    modbus_t *ctx = (modbus_t *)calloc(1U, sizeof(*ctx));
    if (ctx != NULL) { ctx->slave = -1; fake_modbus_created++; }
    return ctx;
}

int modbus_set_response_timeout(modbus_t *ctx, uint32_t sec, uint32_t usec)
{
    if (ctx == NULL || sec != 0U) { errno = EINVAL; return -1; }
    fake_modbus_response_timeout_us = usec; return 0;
}
int modbus_set_byte_timeout(modbus_t *ctx, uint32_t sec, uint32_t usec)
{
    if (ctx == NULL || sec != 0U) { errno = EINVAL; return -1; }
    fake_modbus_byte_timeout_us = usec; return 0;
}
int modbus_connect(modbus_t *ctx)
{
    if (ctx == NULL || fake_modbus_connect_fails) { errno = EIO; return -1; }
    ctx->connected = 1; return 0;
}
void modbus_close(modbus_t *ctx) { if (ctx != NULL) { ctx->connected = 0; fake_modbus_closed++; } }
void modbus_free(modbus_t *ctx) { if (ctx != NULL) { free(ctx); fake_modbus_freed++; } }
int modbus_set_slave(modbus_t *ctx, int slave)
{
    if (ctx == NULL || slave < 1 || slave > 247) { errno = EINVAL; return -1; }
    ctx->slave = slave; fake_modbus_set_slave_calls++; return 0;
}
int modbus_read_registers(modbus_t *ctx, int address, int count, uint16_t *data)
{
    (void)address;
    if (ctx == NULL || count <= 0 || data == NULL) { errno = EINVAL; return -1; }
    fake_modbus_read_calls++;
    if (fake_modbus_read_fail) {
        errno = fake_modbus_operation_errno;
        return -1;
    }
    data[0] = 0x1234U;
    return count;
}
int modbus_write_register(modbus_t *ctx, int address, uint16_t value)
{
    (void)address;
    (void)value;
    if (ctx == NULL) { errno = EINVAL; return -1; }
    fake_modbus_write_calls++;
    if (fake_modbus_write_fail) {
        errno = fake_modbus_operation_errno;
        return -1;
    }
    return 1;
}
int modbus_write_registers(modbus_t *ctx, int address, int count, const uint16_t *data)
{
    (void)address;
    if (ctx == NULL || count <= 0 || data == NULL) {
        errno = EINVAL;
        return -1;
    }
    fake_modbus_write_registers_calls++;
    if (fake_modbus_write_registers_fail) {
        errno = fake_modbus_operation_errno;
        return -1;
    }
    return count;
}
int modbus_send_raw_request(modbus_t *ctx, const uint8_t *request, int length)
{ (void)request; return ctx != NULL ? length + 2 : -1; }
int modbus_receive_confirmation_fixed(modbus_t *ctx, uint8_t *response, int expected_length, uint8_t expected_function)
{ (void)ctx; (void)response; (void)expected_length; (void)expected_function; errno = ETIMEDOUT; return -1; }

int modbus_flush(modbus_t *ctx)
{
    if (ctx == NULL) {
        errno = EINVAL;
        return -1;
    }
    fake_modbus_flush_calls++;
    if (fake_modbus_flush_fail) {
        errno = fake_modbus_flush_errno;
        return -1;
    }
    return 0;
}
