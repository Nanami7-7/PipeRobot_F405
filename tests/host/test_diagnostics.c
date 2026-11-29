#include "diagnostics.h"
#include "diagnostics_worker.h"
#include "dc_motor.h"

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
    uint8_t legacy[DIAGNOSTICS_LEGACY_SLOT_SIZE * DIAGNOSTICS_STORAGE_SLOT_COUNT];
    size_t read_calls;
    size_t legacy_read_calls;
    size_t write_calls;
    size_t erase_calls;
    size_t fail_write_call;
    int fail_all_writes;
    int fail_read;
    int fail_legacy_read;
    int fail_erase;
};

static void fake_flash_init(struct fake_flash *flash)
{
    memset(flash, UINT8_C(0xFF), sizeof(*flash));
    flash->read_calls = 0U;
    flash->legacy_read_calls = 0U;
    flash->write_calls = 0U;
    flash->erase_calls = 0U;
    flash->fail_write_call = 0U;
    flash->fail_all_writes = 0;
    flash->fail_read = 0;
    flash->fail_legacy_read = 0;
    flash->fail_erase = 0;
}

static int fake_read(void *context,
                    uint32_t address,
                    void *data,
                    size_t length)
{
    struct fake_flash *flash = (struct fake_flash *)context;

    ++flash->read_calls;
    if (flash->fail_read || (size_t)address + length > sizeof(flash->bytes)) {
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
    if (flash->fail_all_writes ||
        (flash->fail_write_call != 0U &&
         flash->write_calls == flash->fail_write_call) ||
        (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    /* 用 1->0 的方式模拟页编程；diagnostics 负责先擦槽。 */
    for (index = 0U; index < length; ++index) {
        flash->bytes[address + index] &= source[index];
    }
    return 0;
}

static int fake_erase(void *context, uint32_t address, size_t length)
{
    struct fake_flash *flash = (struct fake_flash *)context;

    ++flash->erase_calls;
    if (flash->fail_erase || (size_t)address + length > sizeof(flash->bytes)) {
        return -1;
    }
    memset(&flash->bytes[address], UINT8_C(0xFF), length);
    return 0;
}

static int fake_read_legacy(void *context, uint32_t slot, void *data, size_t length)
{
    struct fake_flash *flash = (struct fake_flash *)context;

    ++flash->legacy_read_calls;
    if (flash->fail_legacy_read ||
        slot >= DIAGNOSTICS_STORAGE_SLOT_COUNT ||
        length != DIAGNOSTICS_LEGACY_SLOT_SIZE) {
        return -1;
    }
    memcpy(data, &flash->legacy[slot * DIAGNOSTICS_LEGACY_SLOT_SIZE], length);
    return 0;
}

static void put16le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void put32le(uint8_t *data, uint32_t value)
{
    for (unsigned i = 0U; i < 4U; ++i) {
        data[i] = (uint8_t)(value >> (8U * i));
    }
}

static void make_legacy_record(uint8_t record[DIAGNOSTICS_LEGACY_SLOT_SIZE],
                               uint32_t sequence)
{
    uint8_t *state = record + DIAGNOSTICS_LEGACY_STATE_OFFSET;

    memset(record, 0, DIAGNOSTICS_LEGACY_SLOT_SIZE);
    put32le(record, DIAGNOSTICS_RECORD_MAGIC);
    put16le(record + 4U, 1U);
    put16le(record + 6U, DIAGNOSTICS_LEGACY_STATE_SIZE);
    put32le(record + 8U, sequence);
    put32le(state, sequence);
    put32le(record + 12U,
            diagnostics_crc32(state, DIAGNOSTICS_LEGACY_STATE_SIZE));
    record[16U] = DIAGNOSTICS_RECORD_COMMIT_VALUE;
}

static const struct diagnostics_storage_ops fake_ops = {
    fake_read,
    fake_write,
    fake_erase,
    fake_read_legacy,
};

static struct diagnostics_storage fake_storage(struct fake_flash *flash)
{
    struct diagnostics_storage storage;

    storage.ops = &fake_ops;
    storage.context = flash;
    storage.capacity = sizeof(flash->bytes);
    return storage;
}

static int persist_aux(struct diagnostics *d, const struct diagnostics_aux_io_state *aux)
{
    int ret=diagnostics_update_aux_io(d,aux);
    return ret?ret:diagnostics_checkpoint(d);
}
static int find_latest_record(const struct fake_flash *flash, size_t *slot,
                              struct diagnostics_storage_record *record)
{
    int found=0; uint32_t latest=0;
    for(size_t i=0;i<DIAGNOSTICS_STORAGE_SLOT_COUNT;++i) {
        struct diagnostics_storage_record r; struct diagnostics_state s;
        memcpy(&r,flash->bytes+i*DIAGNOSTICS_STORAGE_SLOT_SIZE,sizeof(r));
        if(diagnostics_decode_record(&r,&s)!=0) continue;
        if(!found || (int32_t)(s.sequence-latest)>0) {
            found=1; latest=s.sequence; *slot=i; if(record) *record=r;
        }
    }
    return found;
}

static int test_crc_snapshot_and_command_ring(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_axis_status axes[DIAGNOSTICS_AXIS_COUNT] = {0};
    struct diagnostics_aux_io_state aux = {0};
    struct diagnostics_state state;
    struct diagnostics_motion_command command = {0};
    struct diagnostics_motion_command newest;
    struct diagnostics_motion_command previous;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_crc32("123456789", 9U) == UINT32_C(0xCBF43926));

    axes[0].valid_fields = DIAGNOSTICS_STATUS_VALID_POSITION |
                           DIAGNOSTICS_STATUS_VALID_VELOCITY;
    axes[0].state_flags = DIAGNOSTICS_STATE_ENABLED;
    axes[0].position = 0; /* 0 is valid data, not "unavailable". */
    axes[0].velocity = -12;
    axes[1].valid_fields = DIAGNOSTICS_STATUS_VALID_ALARM;
    axes[1].alarm_code = 0x55U;
    axes[2].state_flags = DIAGNOSTICS_STATE_FAULT;
    aux.input_bits = 0x11U;
    aux.output_bits = 0x22U;
    aux.fault_bits = 0x44U;
    CHECK(diagnostics_set_snapshot(&diagnostics, axes, &aux) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_sequence(&diagnostics) == 0U);
    CHECK(flash.write_calls == 0U && flash.erase_calls == 0U);
    CHECK(diagnostics_get_state(&diagnostics, &state) == DIAGNOSTICS_OK);
    CHECK(state.axes[0].position == 0);
    CHECK(state.axes[0].velocity == -12);
    CHECK(state.axes[1].alarm_code == 0x55U);
    CHECK(state.axes[2].state_flags == DIAGNOSTICS_STATE_FAULT);
    CHECK(state.aux_io.output_bits == 0x22U);

    command.sequence = 700U;
    command.timestamp_ms = 100U;
    command.axis = 1U;
    command.type = DIAGNOSTICS_MOTION_MOVE_ABSOLUTE;
    command.position = 1000;
    CHECK(diagnostics_record_motion_command(&diagnostics, &command) ==
          DIAGNOSTICS_OK);
    command.sequence = 701U;
    command.timestamp_ms = 200U;
    command.type = DIAGNOSTICS_MOTION_SET_VELOCITY;
    command.velocity = 300;
    CHECK(diagnostics_record_motion_command(&diagnostics, &command) ==
          DIAGNOSTICS_OK);
    command.sequence = 702U;
    command.timestamp_ms = 300U;
    command.type = DIAGNOSTICS_MOTION_HOME;
    CHECK(diagnostics_record_motion_command(&diagnostics, &command) ==
          DIAGNOSTICS_OK);

    CHECK(diagnostics_get_sequence(&diagnostics) == 3U);
    CHECK(diagnostics_motion_command_count(&diagnostics) == 2U);
    CHECK(diagnostics_get_motion_command(&diagnostics, 0U, &newest) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_get_motion_command(&diagnostics, 1U, &previous) ==
          DIAGNOSTICS_OK);
    CHECK(newest.type == DIAGNOSTICS_MOTION_HOME);
    CHECK(newest.sequence == 702U);
    CHECK(previous.type == DIAGNOSTICS_MOTION_SET_VELOCITY);
    CHECK(previous.velocity == 300);
    CHECK(diagnostics_get_motion_command(&diagnostics, 2U, &newest) ==
          DIAGNOSTICS_ERR_NOT_FOUND);
    return 0;
}

static int test_event_ring_clear_and_special_events(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_event event;
    size_t before_clear;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    for (uint32_t index = 0U; index < 10U; ++index) {
        CHECK(diagnostics_record_fault(&diagnostics, index, 1U,
                                       0x100U + index, (int32_t)index) ==
              DIAGNOSTICS_OK);
    }
    CHECK(diagnostics_event_count(&diagnostics) ==
          DIAGNOSTICS_EVENT_HISTORY_CAPACITY);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_FAULT);
    CHECK(event.code == 0x109U);
    CHECK(diagnostics_get_event(&diagnostics, 7U, &event) == DIAGNOSTICS_OK);
    CHECK(event.code == 0x102U);

    CHECK(diagnostics_record_reset(&diagnostics, 20U, 7U, -1) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_record_iwdg(&diagnostics, 21U, -2) == DIAGNOSTICS_OK);
    CHECK(diagnostics_record_host_disconnect(&diagnostics, 22U, -3) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_HOST_DISCONNECT);
    CHECK(diagnostics_get_event(&diagnostics, 1U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_IWDG);

    before_clear = diagnostics_event_count(&diagnostics);
    CHECK(diagnostics_request_clear(&diagnostics) == DIAGNOSTICS_OK);
    CHECK(diagnostics_clear_is_unconfirmed(&diagnostics));
    CHECK(diagnostics_event_count(&diagnostics) == before_clear);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_HOST_DISCONNECT);
    CHECK(diagnostics_confirm_clear(&diagnostics) == DIAGNOSTICS_OK);
    CHECK(!diagnostics_clear_is_unconfirmed(&diagnostics));
    CHECK(diagnostics_event_count(&diagnostics) == before_clear);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_HOST_DISCONNECT);
    return 0;
}

static int test_stop_failure_event_helper(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics uninitialized = {0};
    struct diagnostics_event event;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);

    CHECK(diagnostics_record_stop_failure(&diagnostics, 1234U, 2U,
                                          UINT32_C(0x55AA), -17) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(diagnostics_get_event(&diagnostics, 0U, &event) == DIAGNOSTICS_OK);
    CHECK(event.type == DIAGNOSTICS_EVENT_STOP_FAILURE);
    CHECK(event.timestamp_ms == 1234U);
    CHECK(event.axis == 2U);
    CHECK(event.code == UINT32_C(0x55AA));
    CHECK(event.detail == -17);
    CHECK(event.reserved == 0U);

    CHECK(diagnostics_record_stop_failure(&diagnostics, 1235U, 0U,
                                          UINT32_C(0x1), 0) ==
          DIAGNOSTICS_ERR_INVALID);
    CHECK(diagnostics_record_stop_failure(&diagnostics, 1235U, 5U,
                                          UINT32_C(0x2), 0) ==
          DIAGNOSTICS_ERR_INVALID);
    CHECK(diagnostics_record_stop_failure(&diagnostics, 1235U,
                                          DIAGNOSTICS_AXIS_NONE,
                                          UINT32_C(0x3), 0) ==
          DIAGNOSTICS_ERR_INVALID);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);

    CHECK(diagnostics_record_stop_failure(&uninitialized, 1236U, 1U,
                                          UINT32_C(0x4), 0) ==
          DIAGNOSTICS_ERR_NOT_INITIALIZED);
    return 0;
}

static int test_persistence_bad_crc_and_commit(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics first = {0};
    struct diagnostics second = {0};
    struct diagnostics third = {0};
    struct diagnostics_aux_io_state aux = {0};
    size_t latest_slot;
    struct diagnostics_storage_record record;
    uint8_t zero_commit = 0U;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&first, &storage) == DIAGNOSTICS_OK);
    aux.input_bits = 1U;
    CHECK(persist_aux(&first, &aux) == DIAGNOSTICS_OK);
    aux.input_bits = 2U;
    CHECK(persist_aux(&first, &aux) == DIAGNOSTICS_OK);
    CHECK(find_latest_record(&flash, &latest_slot, &record));
    flash.bytes[latest_slot * DIAGNOSTICS_STORAGE_SLOT_SIZE +
                DIAGNOSTICS_RECORD_CRC_OFFSET] ^= 1U;

    CHECK(diagnostics_init(&second, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_sequence(&second) == 1U);
    CHECK(diagnostics_get_invalid_record_count(&second) == 1U);
    CHECK(diagnostics_get_aux_io(&second, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.input_bits == 1U);

    /* 破坏另一个仍然有效的 commit；CRC 坏记录和 commit 坏记录均应被忽略。 */
    flash.bytes[0U * DIAGNOSTICS_STORAGE_SLOT_SIZE +
                DIAGNOSTICS_RECORD_COMMIT_OFFSET] = zero_commit;
    CHECK(diagnostics_init(&third, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_sequence(&third) == 0U);
    CHECK(diagnostics_get_invalid_record_count(&third) == 2U);
    CHECK(diagnostics_get_aux_io(&third, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.input_bits == 0U);
    return 0;
}

static int test_write_failure_and_slot_overwrite(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics recovered = {0};
    struct diagnostics_aux_io_state aux = {0};
    struct diagnostics_state before;
    size_t index;
    size_t valid_records = 0U;
    uint32_t minimum_sequence = UINT32_MAX;
    uint32_t maximum_sequence = 0U;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    aux.input_bits = 1U;
    CHECK(persist_aux(&diagnostics, &aux) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_state(&diagnostics, &before) == DIAGNOSTICS_OK);

    flash.fail_write_call = flash.write_calls + 1U;
    aux.input_bits = 99U;
    CHECK(persist_aux(&diagnostics, &aux) ==
          DIAGNOSTICS_ERR_STORAGE);
    CHECK(diagnostics_get_sequence(&diagnostics) == before.sequence);
    CHECK(diagnostics_get_aux_io(&diagnostics, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.input_bits == 99U); /* RAM snapshots survive persistence failure. */
    flash.fail_write_call = 0U;
    CHECK(persist_aux(&diagnostics, &aux) == DIAGNOSTICS_OK);

    for (index = 0U; index < DIAGNOSTICS_STORAGE_SLOT_COUNT + 4U; ++index) {
        aux.input_bits = (uint32_t)(100U + index);
        CHECK(persist_aux(&diagnostics, &aux) == DIAGNOSTICS_OK);
    }
    CHECK(diagnostics_get_sequence(&diagnostics) ==
          2U + DIAGNOSTICS_STORAGE_SLOT_COUNT + 4U);
    for (index = 0U; index < DIAGNOSTICS_STORAGE_SLOT_COUNT; ++index) {
        struct diagnostics_storage_record record;
        struct diagnostics_state decoded;
        memcpy(&record,flash.bytes+index*DIAGNOSTICS_STORAGE_SLOT_SIZE,sizeof(record));
        if(diagnostics_decode_record(&record,&decoded)==DIAGNOSTICS_OK) {
            ++valid_records;
            if(decoded.sequence<minimum_sequence) minimum_sequence=decoded.sequence;
            if(decoded.sequence>maximum_sequence) maximum_sequence=decoded.sequence;
        }
    }
    CHECK(valid_records == DIAGNOSTICS_STORAGE_SLOT_COUNT);
    CHECK(minimum_sequence == 7U);
    CHECK(maximum_sequence == diagnostics_get_sequence(&diagnostics));

    CHECK(diagnostics_init(&recovered, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_get_sequence(&recovered) ==
          diagnostics_get_sequence(&diagnostics));
    CHECK(diagnostics_get_aux_io(&recovered, &aux) == DIAGNOSTICS_OK);
    CHECK(aux.input_bits == 100U + DIAGNOSTICS_STORAGE_SLOT_COUNT + 3U);
    return 0;
}

static int test_dynamic_dc_snapshot_age(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_state state;
    struct dc_motor_snapshot snapshot = {0};

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    snapshot.result = 0U;
    snapshot.valid_fields = DC_MOTOR_VALID_TARGET;
    snapshot.state_valid = DC_MOTOR_STATE_MASK;
    snapshot.state_flags = DC_MOTOR_STATE_ENABLED;
    snapshot.target_rpm = 1234U;
    CHECK(diagnostics_update_dc_status(&diagnostics, &snapshot, 100U) ==
          DIAGNOSTICS_OK);
    CHECK(diagnostics_get_state_at(&diagnostics, 250U, &state) ==
          DIAGNOSTICS_OK);
    CHECK(state.dc.target_rpm == 1234U);
    CHECK(state.dc.snapshot_age_ms == 150U);
    return 0;
}

static int test_deferred_migration_is_worker_owned(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    uint8_t legacy[DIAGNOSTICS_LEGACY_SLOT_SIZE];
    size_t writes;
    size_t erases;

    fake_flash_init(&flash);
    make_legacy_record(legacy, 7U);
    memcpy(flash.legacy, legacy, sizeof(legacy));
    storage = fake_storage(&flash);

    CHECK(diagnostics_init_deferred(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics.migration_pending != 0U);
    CHECK(flash.write_calls == 0U && flash.erase_calls == 0U);

    diagnostics_worker_init(&worker, &diagnostics);
    worker.stepping = 1U;
    CHECK(diagnostics_worker_complete_migration(&worker) ==
          DIAGNOSTICS_ERR_BUSY);
    CHECK(flash.write_calls == 0U && flash.erase_calls == 0U);
    worker.stepping = 0U;
    CHECK(diagnostics_worker_complete_migration(&worker) == DIAGNOSTICS_OK);
    CHECK(flash.write_calls != 0U && flash.erase_calls != 0U);
    writes = flash.write_calls;
    erases = flash.erase_calls;

    CHECK(diagnostics_worker_complete_migration(&worker) == DIAGNOSTICS_OK);
    CHECK(flash.write_calls == writes && flash.erase_calls == erases);
    return 0;
}

static int test_deferred_migration_retry_after_read_failure(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    uint8_t legacy[DIAGNOSTICS_LEGACY_SLOT_SIZE];

    fake_flash_init(&flash);
    make_legacy_record(legacy, 9U);
    memcpy(flash.legacy, legacy, sizeof(legacy));
    storage = fake_storage(&flash);

    flash.fail_legacy_read = 1;
    CHECK(diagnostics_init_deferred(&diagnostics, &storage) ==
          DIAGNOSTICS_ERR_STORAGE);
    CHECK(flash.write_calls == 0U && flash.erase_calls == 0U);

    flash.fail_legacy_read = 0;
    CHECK(diagnostics_init_deferred(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics.migration_pending != 0U);
    diagnostics_worker_init(&worker, &diagnostics);
    CHECK(diagnostics_worker_complete_migration(&worker) == DIAGNOSTICS_OK);
    CHECK(flash.write_calls != 0U && flash.erase_calls != 0U);
    return 0;
}

static int test_worker_storage_retry_and_forget(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    struct diagnostics_worker_completion completion;
    struct diagnostics_event event = {0};
    const uint32_t first_now = UINT32_MAX - 49U;
    size_t writes_after_failure;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    diagnostics_worker_init(&worker, &diagnostics);

    event.type = DIAGNOSTICS_EVENT_FAULT;
    event.axis = DIAGNOSTICS_AXIS_NONE;
    event.timestamp_ms = 123U;
    event.code = 0x55AAU;
    event.detail = -7;
    CHECK(diagnostics_worker_submit_event(&worker, &event, 10U, 1U) ==
          DIAGNOSTICS_OK);

    /* Fail the first payload write. The request must remain active and must
     * not publish a completion until the retry succeeds. */
    flash.fail_write_call = flash.write_calls + 1U;
    CHECK(diagnostics_worker_step_at(&worker, first_now) == DIAGNOSTICS_OK);
    CHECK(worker.active_pending != 0U);
    CHECK(worker.retry_after_ms == 50U);
    CHECK(diagnostics_event_count(&diagnostics) == 0U);
    CHECK(diagnostics_worker_poll_completion(&worker, &completion) ==
          DIAGNOSTICS_ERR_NOT_FOUND);
    writes_after_failure = flash.write_calls;

    /* 0xFFFFFFFF -> 0x00000000 wrap must not make the retry run early. */
    CHECK(diagnostics_worker_step_at(&worker, 49U) == DIAGNOSTICS_ERR_BUSY);
    CHECK(flash.write_calls == writes_after_failure);

    flash.fail_write_call = 0U;
    CHECK(diagnostics_worker_step_at(&worker, 50U) == DIAGNOSTICS_OK);
    CHECK(worker.active_pending == 0U);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(diagnostics_worker_poll_token(&worker, 10U, 1U, &completion) ==
          DIAGNOSTICS_OK);
    CHECK(completion.status == DIAGNOSTICS_OK);
    CHECK(completion.kind == DIAGNOSTICS_WORKER_EVENT);
    CHECK(diagnostics_worker_step_at(&worker, 51U) == DIAGNOSTICS_ERR_NOT_FOUND);
    CHECK(diagnostics_worker_poll_completion(&worker, &completion) ==
          DIAGNOSTICS_ERR_NOT_FOUND);

    /* Forget suppresses notification only. It must not cancel the retained
     * request while that request is waiting for its retry deadline. */
    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    memset(&diagnostics, 0, sizeof(diagnostics));
    memset(&worker, 0, sizeof(worker));
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    diagnostics_worker_init(&worker, &diagnostics);
    event.timestamp_ms = 456U;
    CHECK(diagnostics_worker_submit_event(&worker, &event, 11U, 2U) ==
          DIAGNOSTICS_OK);
    flash.fail_write_call = flash.write_calls + 1U;
    CHECK(diagnostics_worker_step_at(&worker, 2000U) == DIAGNOSTICS_OK);
    CHECK(worker.active_pending != 0U);
    diagnostics_worker_forget(&worker, 11U, 2U);
    CHECK(worker.active_pending != 0U);
    flash.fail_write_call = 0U;
    CHECK(diagnostics_worker_step_at(&worker, 2099U) == DIAGNOSTICS_ERR_BUSY);
    CHECK(diagnostics_worker_step_at(&worker, 2100U) == DIAGNOSTICS_OK);
    CHECK(worker.active_pending == 0U);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    CHECK(diagnostics_worker_poll_completion(&worker, &completion) ==
          DIAGNOSTICS_ERR_NOT_FOUND);

    return 0;
}

static int test_worker_queue_full_does_not_latch_storage_error(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    struct diagnostics_event event = {0};
    struct diagnostics_state state;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    diagnostics_worker_init(&worker, &diagnostics);

    event.type = DIAGNOSTICS_EVENT_FAULT;
    event.axis = DIAGNOSTICS_AXIS_NONE;
    event.timestamp_ms = 100U;
    for (unsigned i = 0U; i < DIAGNOSTICS_WORKER_QUEUE_CAPACITY; ++i) {
        CHECK(diagnostics_worker_submit_event(&worker, &event, i + 1U, 1U) ==
              DIAGNOSTICS_OK);
    }
    CHECK(diagnostics_worker_submit_event(&worker, &event, 100U, 1U) ==
          DIAGNOSTICS_ERR_QUEUE_FULL);
    CHECK(diagnostics_get_state(&diagnostics, &state) == DIAGNOSTICS_OK);
    CHECK((state.reserved & DIAGNOSTICS_STORAGE_ERROR_LATCH) == 0U);
    return 0;
}


/* 审核（第 16 轮）要求的决定性用例：
 * 预置一条 clear=0/1 的【已确认】持久化记录 → 重新 init 恢复 → 追加 RESET
 * ⇒ 最新记录应为 clear=1/0（事件追加会重置 CLEAR 生命周期）。
 * 若此用例通过，说明"恢复旧标志覆盖"与"采样竞态"两个假设都不成立，
 * 真机上 dseq=186 记录中 RESET 与 0/1 并存的现象需要另找解释。
 */
static int test_reset_after_confirmed_clear(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_state state;
    struct diagnostics_storage_record record;
    size_t slot;
    size_t events_before;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);

    /* ① 建立并持久化 clear=0/1（已确认）状态 */
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    CHECK(diagnostics_record_host_disconnect(&diagnostics, 1000U, 1) == DIAGNOSTICS_OK);
    CHECK(diagnostics_request_clear(&diagnostics) == DIAGNOSTICS_OK);
    CHECK(diagnostics_confirm_clear(&diagnostics) == DIAGNOSTICS_OK);
    CHECK(diagnostics_checkpoint(&diagnostics) == DIAGNOSTICS_OK);
    CHECK(diagnostics_clear_is_unconfirmed(&diagnostics) == 0);

    /* ② 模拟重启：清空内存后从存储恢复 */
    memset(&diagnostics, 0, sizeof(diagnostics));
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    events_before = diagnostics_event_count(&diagnostics);

    /* ③ 追加 RESET（等价于启动时复位原因落盘） */
    CHECK(diagnostics_record_reset(&diagnostics, 2000U, UINT32_C(0x0E000000), 3) == DIAGNOSTICS_OK);

    /* ④ 最新持久化记录：CLEAR 标志必须被重置为 1/0 */
    CHECK(find_latest_record(&flash, &slot, &record) == 1);
    CHECK(diagnostics_decode_record(&record, &state) == 0);
    CHECK(state.clear_requested == 0U);
    CHECK(state.clear_unconfirmed == 1U);
    CHECK(state.clear_confirmed == 0U);
    CHECK(diagnostics_event_count(&diagnostics) >= events_before);
    return 0;
}

static int test_worker_retry_is_bounded_and_unblocks_queue(void)
{
    struct fake_flash flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics = {0};
    struct diagnostics_worker worker = {0};
    struct diagnostics_worker_completion completion;
    struct diagnostics_event event = {0};
    uint32_t now = 1000U;
    unsigned steps = 0U;

    fake_flash_init(&flash);
    storage = fake_storage(&flash);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    diagnostics_worker_init(&worker, &diagnostics);

    event.type = DIAGNOSTICS_EVENT_FAULT;
    event.axis = DIAGNOSTICS_AXIS_NONE;
    event.timestamp_ms = 321U;
    event.code = 0x1234U;
    CHECK(diagnostics_worker_submit_event(&worker, &event, 20U, 1U) ==
          DIAGNOSTICS_OK);

    /* Every write fails: a retryable request must give up after a bounded
     * number of attempts instead of holding the FIFO behind it forever. */
    flash.fail_all_writes = 1;
    CHECK(diagnostics_worker_step_at(&worker, now) == DIAGNOSTICS_OK);
    while (worker.active_pending != 0U && steps < 10U) {
        now = worker.retry_after_ms;
        CHECK(diagnostics_worker_step_at(&worker, now) == DIAGNOSTICS_OK);
        ++steps;
    }
    CHECK(worker.active_pending == 0U);
    CHECK(steps < 10U);
    CHECK(diagnostics_worker_poll_token(&worker, 20U, 1U, &completion) ==
          DIAGNOSTICS_OK);
    CHECK(completion.status == DIAGNOSTICS_ERR_STORAGE);
    CHECK(diagnostics_event_count(&diagnostics) == 0U);

    /* The queue moved on: a healthy request submitted afterwards succeeds. */
    event.timestamp_ms = 654U;
    CHECK(diagnostics_worker_submit_event(&worker, &event, 21U, 1U) ==
          DIAGNOSTICS_OK);
    flash.fail_all_writes = 0;
    CHECK(diagnostics_worker_step_at(&worker, now + 1U) == DIAGNOSTICS_OK);
    CHECK(diagnostics_worker_poll_token(&worker, 21U, 1U, &completion) ==
          DIAGNOSTICS_OK);
    CHECK(completion.status == DIAGNOSTICS_OK);
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    return 0;
}

int main(void)
{
    CHECK(test_reset_after_confirmed_clear() == 0);
    CHECK(test_crc_snapshot_and_command_ring() == 0);
    CHECK(test_event_ring_clear_and_special_events() == 0);
    CHECK(test_stop_failure_event_helper() == 0);
    CHECK(test_persistence_bad_crc_and_commit() == 0);
    CHECK(test_write_failure_and_slot_overwrite() == 0);
    CHECK(test_dynamic_dc_snapshot_age() == 0);
    CHECK(test_deferred_migration_is_worker_owned() == 0);
    CHECK(test_deferred_migration_retry_after_read_failure() == 0);
    CHECK(test_worker_storage_retry_and_forget() == 0);
    CHECK(test_worker_retry_is_bounded_and_unblocks_queue() == 0);
    CHECK(test_worker_queue_full_does_not_latch_storage_error() == 0);
    puts("diagnostics tests: PASS");
    return 0;
}
