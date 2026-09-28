#ifndef TEST_MODBUS_H
#define TEST_MODBUS_H
#include <stdint.h>
#define MODBUS_MAX_PDU_LENGTH 253
#define MODBUS_MAX_ADU_LENGTH 260
#define MODBUS_EXCEPTION_MAX 12
#define MODBUS_ENOBASE 112345678
#define EMBXILFUN (MODBUS_ENOBASE + 1)
#define EMBXGTAR (MODBUS_ENOBASE + 10)
#define EMBBADCRC (EMBXGTAR + 1)
#define EMBBADDATA (EMBXGTAR + 2)
#define EMBBADEXC (EMBXGTAR + 3)
#define EMBUNKEXC (EMBXGTAR + 4)
#define EMBBADSLAVE (EMBXGTAR + 6)
typedef struct _modbus {
    int slave;
    int connected;
} modbus_t;
modbus_t *modbus_new_st_rtu(const char *device, int baud, char parity, int data_bits, int stop_bits);
int modbus_set_response_timeout(modbus_t *ctx, uint32_t sec, uint32_t usec);
int modbus_set_byte_timeout(modbus_t *ctx, uint32_t sec, uint32_t usec);
int modbus_connect(modbus_t *ctx);
void modbus_close(modbus_t *ctx);
void modbus_free(modbus_t *ctx);
int modbus_set_slave(modbus_t *ctx, int slave);
int modbus_read_registers(modbus_t *ctx, int address, int count, uint16_t *data);
int modbus_write_register(modbus_t *ctx, int address, uint16_t value);
int modbus_write_registers(modbus_t *ctx, int address, int count, const uint16_t *data);
int modbus_send_raw_request(modbus_t *ctx, const uint8_t *request, int length);
int modbus_receive_confirmation_fixed(modbus_t *ctx, uint8_t *response, int expected_length, uint8_t expected_function);
int modbus_flush(modbus_t *ctx);
#endif
