#include "diagnostics.h"

#include <stdio.h>
#include <string.h>

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct fault_flash {
    uint8_t bytes[DIAGNOSTICS_STORAGE_REQUIRED_SIZE];
    size_t write_calls;
    size_t partial_write_call;
    size_t partial_write_bytes;
    int fail_erase;
};

static void flash_reset(struct fault_flash *flash)
{
    memset(flash, 0, sizeof(*flash));
    memset(flash->bytes, UINT8_C(0xFF), sizeof(flash->bytes));
}

static int flash_read(void *context, uint32_t address, void *data, size_t length)
{
    struct fault_flash *flash = (struct fault_flash *)context;
    if ((size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memcpy(data, &flash->bytes[address], length);
    return 0;
}

static int flash_write(void *context, uint32_t address, const void *data,
                       size_t length)
{
    struct fault_flash *flash = (struct fault_flash *)context;
    const uint8_t *source = (const uint8_t *)data;
    size_t accepted = length;
    size_t index;

    ++flash->write_calls;
    if ((size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    if (flash->write_calls == flash->partial_write_call &&
        flash->partial_write_bytes < accepted) {
        accepted = flash->partial_write_bytes;
    }
    for (index = 0U; index < accepted; ++index) {
        flash->bytes[address + index] &= source[index];
    }
    return accepted == length ? 0 : -1;
}

static int flash_erase(void *context, uint32_t address, size_t length)
{
    struct fault_flash *flash = (struct fault_flash *)context;
    if (flash->fail_erase || (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memset(&flash->bytes[address], UINT8_C(0xFF), length);
    return 0;
}

static const struct diagnostics_storage_ops OPS = {
    flash_read,
    flash_write,
    flash_erase,
    NULL,
};

static struct diagnostics_storage storage_for(struct fault_flash *flash)
{
    struct diagnostics_storage storage = {
        &OPS,
        flash,
        sizeof(flash->bytes),
    };
    return storage;
}

static int persist_aux(struct diagnostics *d,const struct diagnostics_aux_io_state *aux)
{ int ret=diagnostics_update_aux_io(d,aux); return ret?ret:diagnostics_checkpoint(d); }

static int test_partial_record_is_not_recovered(void)
{
    struct fault_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics first = {0};
    struct diagnostics recovered = {0};
    struct diagnostics_aux_io_state aux = {0};

    flash_reset(&flash);
    storage = storage_for(&flash);
    CHECK(diagnostics_init(&first, &storage) == DIAGNOSTICS_OK);

    aux.input_bits = 0x11U;
    CHECK(persist_aux(&first, &aux) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_sequence(&first) == 1U);

    /* Erase succeeds, then the record body is torn halfway through. */
    flash.partial_write_call = flash.write_calls + 1U;
    flash.partial_write_bytes = DIAGNOSTICS_STORAGE_SLOT_SIZE / 2U;
    aux.input_bits = 0x22U;
    CHECK(persist_aux(&first, &aux) == DIAGNOSTICS_ERR_STORAGE);
    CHECK(diagnostics_get_sequence(&first) == 1U);
    CHECK(diagnostics_get_aux_io(&first, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.input_bits == 0x22U); /* The latest RAM sample was not persisted. */

    CHECK(diagnostics_init(&recovered, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_sequence(&recovered) == 1U);
    CHECK(diagnostics_get_invalid_record_count(&recovered) == 1U);
    CHECK(diagnostics_get_aux_io(&recovered, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.input_bits == 0x11U);
    return 0;
}

static int test_erase_failure_does_not_mutate_state(void)
{
    struct fault_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_aux_io_state aux = {0};

    flash_reset(&flash);
    storage = storage_for(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    aux.output_bits = 0x33U;
    CHECK(persist_aux(&diagnostics, &aux) == DIAGNOSTICS_OK);
    flash.fail_erase = 1;
    aux.output_bits = 0x44U;
    CHECK(persist_aux(&diagnostics, &aux) == DIAGNOSTICS_ERR_STORAGE);
    CHECK(diagnostics_get_aux_io(&diagnostics, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.output_bits == 0x44U);
    CHECK(diagnostics_get_sequence(&diagnostics) == 1U);
    return 0;
}

int main(void)
{
    CHECK(test_partial_record_is_not_recovered() == 0);
    CHECK(test_erase_failure_does_not_mutate_state() == 0);
    puts("storage fault injection tests: PASS");
    return 0;
}
