#include <stdio.h>
#include <string.h>

#include "host_diagnostic_service.h"
#include "../../Core/BSP/Motor/dc_motor.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); return 1; \
} } while (0)

/* Protocol action values are private to the service implementation; keep the
 * test values local rather than widening the public API just for tests. */
#define TEST_CLEAR_TRANSFER 0x00U
#define TEST_REQUEST_CLEAR  0x01U
#define TEST_CONFIRM_CLEAR  0x02U
#define TEST_CANCEL_CLEAR   0x03U

struct flash_mock { unsigned char bytes[DIAGNOSTICS_STORAGE_REQUIRED_SIZE]; };

static int flash_read(void *context, uint32_t address, void *data, size_t length)
{
    struct flash_mock *flash = (struct flash_mock *)context;
    if ((size_t)address + length > sizeof(flash->bytes)) return -1;
    memcpy(data, &flash->bytes[address], length);
    return 0;
}

static int flash_write(void *context, uint32_t address, const void *data,
                       size_t length)
{
    struct flash_mock *flash = (struct flash_mock *)context;
    if ((size_t)address + length > sizeof(flash->bytes)) return -1;
    memcpy(&flash->bytes[address], data, length);
    return 0;
}

static int flash_erase(void *context, uint32_t address, size_t length)
{
    struct flash_mock *flash = (struct flash_mock *)context;
    if ((size_t)address + length > sizeof(flash->bytes)) return -1;
    memset(&flash->bytes[address], 0xFF, length);
    return 0;
}

static void request(struct host_protocol_frame *frame, uint16_t sequence,
                    uint8_t command, uint16_t payload_length)
{
    host_protocol_frame_init(frame, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, 0U);
    frame->payload_length = payload_length;
}


static const struct diagnostics_storage_ops g_storage_ops = {
    flash_read, flash_write, flash_erase, NULL
};

static int init_test_diagnostics(struct flash_mock *flash,
                                 struct diagnostics *diagnostics)
{
    struct diagnostics_storage storage;
    struct diagnostics_event event;

    memset(flash, 0xFF, sizeof(*flash));
    storage.ops = &g_storage_ops;
    storage.context = flash;
    storage.capacity = sizeof(flash->bytes);
    if (diagnostics_init(diagnostics, &storage) != DIAGNOSTICS_OK) {
        return 0;
    }
    memset(&event, 0, sizeof(event));
    event.type = DIAGNOSTICS_EVENT_RESET;
    event.axis = DIAGNOSTICS_AXIS_NONE;
    event.code = 0x1234U;
    event.timestamp_ms = 99U;
    return diagnostics_record_event(diagnostics, &event) == DIAGNOSTICS_OK;
}

static int get_result(const struct host_protocol_frame *frame,
                      uint16_t *result)
{
    return host_protocol_payload_read_u16(frame->payload,
                                          frame->payload_length, 0U,
                                          result) == HOST_PROTOCOL_OK;
}

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static uint32_t crc32_ieee(const uint8_t *data, size_t length)
{
    uint32_t crc = UINT32_C(0xFFFFFFFF);
    size_t index;
    unsigned int bit;

    for (index = 0U; index < length; ++index) {
        crc ^= data[index];
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U
                      ? (crc >> 1U) ^ UINT32_C(0xEDB88320)
                      : crc >> 1U;
        }
    }
    return ~crc;
}

/* Old protocol/ACK tests drive the separate task explicitly. New staging tests
 * below call handle() directly and assert that it never performs storage I/O. */
static int test_handle_and_flush(struct host_diagnostic_service *s,
    const struct host_protocol_frame *req,struct host_protocol_frame *resp,bool *has)
{
    int ret=host_diagnostic_service_handle(s,req,resp,has,1234U);
    if(ret==HOST_PROTOCOL_OK && !*has && s->persistence_pending) {
        ret=diagnostics_worker_step(s->worker);
        if(ret!=DIAGNOSTICS_OK) return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
        return host_diagnostic_service_poll_persistence(s,resp,has);
    }
    return ret;
}

static int send_ack(struct host_diagnostic_service *service,
                    uint16_t sequence, uint16_t stream_id,
                    uint8_t kind, uint16_t fragment_index,
                    struct host_protocol_frame *response)
{
    struct host_protocol_frame request_frame;
    bool has_response = false;

    request(&request_frame, sequence, HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_ACK_REQUEST_LENGTH);
    request_frame.payload[0] = (uint8_t)(stream_id & 0xFFU);
    request_frame.payload[1] = (uint8_t)(stream_id >> 8U);
    request_frame.payload[2] = kind;
    request_frame.payload[3] = (uint8_t)(fragment_index & 0xFFU);
    request_frame.payload[4] = (uint8_t)(fragment_index >> 8U);
    return test_handle_and_flush(service, &request_frame, response,
                                          &has_response) == HOST_PROTOCOL_OK &&
           has_response;
}

static int test_fragment_stream_and_ack_order(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct host_protocol_frame fragment;
    uint16_t stream_id;
    uint16_t total;
    uint16_t current;
    uint16_t result;
    uint16_t i;
    bool has_response;
    uint8_t flags;
    uint8_t data_length;
    uint8_t blob[HOST_DIAGNOSTIC_STREAM_DATA_CAPACITY];
    uint16_t stream_length;
    size_t assembled_length = 0U;
    bool has_frame;
    struct dc_motor_snapshot dc_snapshot;
    const size_t axis4_offset = 8U + (3U * 32U);

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    memset(&dc_snapshot, 0, sizeof(dc_snapshot));
    dc_snapshot.result = 0xBEEFU;
    dc_snapshot.valid_fields = (uint16_t)(DC_MOTOR_VALID_TARGET |
                                          DC_MOTOR_VALID_VOLTAGE |
                                          DC_MOTOR_VALID_FAULT);
    dc_snapshot.state_valid = DC_MOTOR_STATE_MASK;
    dc_snapshot.state_flags = (uint16_t)(DC_MOTOR_STATE_ENABLED |
                                         DC_MOTOR_STATE_OUTPUT_ACTIVE |
                                         DC_MOTOR_STATE_FAULT);
    dc_snapshot.target_rpm = 1450U;
    dc_snapshot.voltage_mV = 24100U;
    dc_snapshot.fault_code = 0x13579BDFU;
    CHECK(diagnostics_update_dc_status(&diagnostics, &dc_snapshot, 1234U) ==
          DIAGNOSTICS_OK);
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    request(&request_frame, 10U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = 0x02U;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(response.type == HOST_PROTOCOL_TYPE_RESPONSE);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &stream_id) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 4U,
                                         &total) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 6U,
                                         &stream_length) == HOST_PROTOCOL_OK);
    CHECK(stream_length > HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH);
    CHECK(total > 1U);
    CHECK(total <= HOST_DIAGNOSTIC_STREAM_MAX_FRAGMENTS);
    CHECK(host_diagnostic_service_stream_active(&service));
    CHECK(host_diagnostic_service_stream_id(&service) == stream_id);

    for (i = 0U; i < total; ++i) {
        if (i == 0U) {
            CHECK(host_diagnostic_service_build_current_frame(
                      &service, 100U, 1000U, &fragment) == HOST_PROTOCOL_OK);
        } else {
            CHECK(host_diagnostic_service_poll(
                      &service, (uint32_t)(1000U + i),
                      (uint16_t)(100U + i), &fragment, &has_frame) ==
                  HOST_PROTOCOL_OK);
            CHECK(has_frame);
        }
        CHECK(fragment.type == HOST_PROTOCOL_TYPE_DIAGNOSTIC);
        CHECK(host_protocol_validate_frame(&fragment) == HOST_PROTOCOL_OK);
        CHECK(host_protocol_payload_read_u16(fragment.payload,
                                             fragment.payload_length, 2U,
                                             &current) == HOST_PROTOCOL_OK);
        CHECK(current == stream_id);
        CHECK(host_protocol_payload_read_u16(fragment.payload,
                                             fragment.payload_length, 4U,
                                             &current) == HOST_PROTOCOL_OK);
        CHECK(current == i);
        CHECK(host_protocol_payload_read_u16(fragment.payload,
                                             fragment.payload_length, 6U,
                                             &current) == HOST_PROTOCOL_OK);
        CHECK(current == total);
        flags = fragment.payload[1];
        CHECK((flags & 0x01U) == (i == 0U ? 0x01U : 0U));
        CHECK((flags & 0x02U) == (i + 1U == total ? 0x02U : 0U));
        data_length = fragment.payload[9];
        CHECK(data_length > 0U && data_length <=
              HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX);
        CHECK((size_t)i * HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX + data_length <=
              sizeof(blob));
        CHECK(assembled_length == (size_t)i * HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX);
        memcpy(&blob[assembled_length],
               &fragment.payload[HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH],
               data_length);
        assembled_length += data_length;

        /* ACK_NEXT(n) confirms [0,n) and makes n the next fragment. */
        CHECK(send_ack(&service, (uint16_t)(300U + i), stream_id,
                       HOST_DIAGNOSTIC_ACK_NEXT, (uint16_t)(i + 1U),
                       &response));
        CHECK(get_result(&response, &result));
        CHECK(result == HOST_PROTOCOL_RESULT_OK);
        CHECK(host_diagnostic_service_current_fragment(&service) ==
              (uint16_t)(i + 1U));
        /* A cumulative duplicate ACK is idempotent. */
        CHECK(send_ack(&service, (uint16_t)(400U + i), stream_id,
                       HOST_DIAGNOSTIC_ACK_NEXT, (uint16_t)i, &response));
        CHECK(get_result(&response, &result));
        CHECK(result == HOST_PROTOCOL_RESULT_OK);
    }
    CHECK(assembled_length == stream_length);
    CHECK(read_u32_le(&blob[assembled_length -
                            HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH +
                            HOST_DIAGNOSTIC_BLOB_TRAILER_MAGIC_OFFSET]) ==
          HOST_DIAGNOSTIC_BLOB_MAGIC);
    CHECK(read_u16_le(&blob[assembled_length -
                            HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH +
                            HOST_DIAGNOSTIC_BLOB_TRAILER_SCHEMA_OFFSET]) ==
          HOST_DIAGNOSTIC_BLOB_SCHEMA_VERSION);
    CHECK(read_u16_le(&blob[assembled_length -
                            HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH +
                            HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH_OFFSET]) ==
          assembled_length);
    CHECK(read_u32_le(&blob[assembled_length -
                            HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH +
                            HOST_DIAGNOSTIC_BLOB_TRAILER_CRC32_OFFSET]) ==
          crc32_ieee(blob, assembled_length - HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH));
    CHECK(host_diagnostic_service_stream_crc32(&service) ==
          read_u32_le(&blob[assembled_length - sizeof(uint32_t)]));

    /* Schema 2: 8-byte body header + three 32-byte RS485 records, then
     * axis-4's 24-byte history record in the documented field order. */
    CHECK(axis4_offset == 104U);
    CHECK(assembled_length >= axis4_offset + 24U +
          HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH);
    CHECK(read_u32_le(&blob[axis4_offset + 0U]) ==
          (DIAGNOSTICS_DC_VALID_STATE |
           DIAGNOSTICS_DC_VALID_TARGET |
           DIAGNOSTICS_DC_VALID_VOLTAGE |
           DIAGNOSTICS_DC_VALID_FAULT));
    CHECK(read_u32_le(&blob[axis4_offset + 4U]) ==
          (uint32_t)(DC_MOTOR_STATE_ENABLED |
                     DC_MOTOR_STATE_OUTPUT_ACTIVE |
                     DC_MOTOR_STATE_FAULT));
    CHECK(read_u32_le(&blob[axis4_offset + 8U]) ==
          dc_snapshot.target_rpm);
    CHECK(read_u32_le(&blob[axis4_offset + 12U]) ==
          dc_snapshot.voltage_mV);
    CHECK(read_u32_le(&blob[axis4_offset + 16U]) ==
          dc_snapshot.fault_code);
    CHECK(read_u32_le(&blob[axis4_offset + 20U]) == 0U);

    {
        uint8_t saved = blob[0];
        blob[0] ^= 0x01U;
        CHECK(read_u32_le(&blob[assembled_length - sizeof(uint32_t)]) !=
              crc32_ieee(blob, assembled_length - HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH));
        blob[0] = saved;
    }
    CHECK(!host_diagnostic_service_stream_active(&service));
    CHECK(host_diagnostic_service_stream_state(&service) ==
          HOST_DIAGNOSTIC_STREAM_COMPLETE);
    CHECK(send_ack(&service, 500U, stream_id, HOST_DIAGNOSTIC_ACK_COMPLETE,
                   0xFFFFU, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    return 0;
}


static int test_repeated_heartbeat_and_get_reuses_stream(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct host_protocol_frame first;
    struct host_protocol_frame repeated;
    uint16_t stream_id;
    uint16_t total;
    uint16_t result;
    bool has_response;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    host_diagnostic_service_note_valid_heartbeat(&service);
    CHECK(host_diagnostic_service_has_announcement(&service));
    CHECK(host_diagnostic_service_build_announcement(&service, 60U, 1000U, &first) ==
          HOST_PROTOCOL_OK);
    stream_id = host_diagnostic_service_stream_id(&service);
    total = host_diagnostic_service_total_fragments(&service);
    CHECK(stream_id != 0U);
    CHECK(total > 0U);

    host_diagnostic_service_note_valid_heartbeat(&service);
    host_diagnostic_service_note_valid_heartbeat(&service);
    CHECK(host_diagnostic_service_has_announcement(&service));
    CHECK(host_diagnostic_service_build_announcement(&service, 61U, 1000U, &repeated) ==
          HOST_PROTOCOL_OK);
    CHECK(host_diagnostic_service_stream_id(&service) == stream_id);
    CHECK(host_diagnostic_service_total_fragments(&service) == total);
    CHECK(repeated.payload_length == first.payload_length);
    CHECK(memcmp(repeated.payload, first.payload, first.payload_length) == 0);

    request(&request_frame, 62U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = HOST_DIAGNOSTIC_RECORD_KIND_EVENT;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == stream_id);
    CHECK(!host_diagnostic_service_has_announcement(&service));

    CHECK(send_ack(&service, 63U, stream_id, HOST_DIAGNOSTIC_ACK_COMPLETE,
                   0xFFFFU, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    return 0;
}

static int test_invalid_diagnostic_parameters(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    uint16_t stream_id;
    uint16_t result;
    bool has_response;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);

    request(&request_frame, 70U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = 0x01U;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    CHECK(!host_diagnostic_service_stream_active(&service));

    request_frame.payload[0] = HOST_DIAGNOSTIC_RECORD_KIND_EVENT;
    request_frame.payload[1] = 0x01U;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);

    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &stream_id) == HOST_PROTOCOL_OK);

    request(&request_frame, 71U, HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH);
    request_frame.payload[2] = 0x00U;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);

    request_frame.payload[0] = (uint8_t)((stream_id + 1U) & 0xFFU);
    request_frame.payload[1] = (uint8_t)((stream_id + 1U) >> 8U);
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);

    request_frame.payload[0] = 1U;
    request_frame.payload[1] = 0U;
    request_frame.payload[2] = 0x01U;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);

    request_frame.payload[0] = 0U;
    request_frame.payload[1] = 0U;
    request_frame.payload[2] = 0xFFU;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);

    request_frame.payload[0] = (uint8_t)(stream_id & 0xFFU);
    request_frame.payload[1] = (uint8_t)(stream_id >> 8U);
    request_frame.payload[2] = 0x00U;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_diagnostic_service_stream_state(&service) ==
          HOST_DIAGNOSTIC_STREAM_ABORTED);
    return 0;
}

static int test_timeout_retry_and_abort(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct host_protocol_frame fragment;
    uint16_t stream_id;
    uint16_t result;
    uint8_t attempt;
    bool has_response;
    bool has_frame;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    request(&request_frame, 20U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = 0x02U;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &stream_id) == HOST_PROTOCOL_OK);
    CHECK(host_diagnostic_service_build_current_frame(&service, 21U, 100U,
                                                      &fragment) ==
          HOST_PROTOCOL_OK);
    for (attempt = 1U; attempt <= HOST_DIAGNOSTIC_STREAM_MAX_RETRIES;
         ++attempt) {
        CHECK(host_diagnostic_service_poll(
                  &service,
                  (uint32_t)(100U + attempt * HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS),
                  (uint16_t)(21U + attempt), &fragment, &has_frame) ==
              HOST_PROTOCOL_OK);
        CHECK(has_frame);
        CHECK(fragment.payload[4] == 0U && fragment.payload[5] == 0U);
    }
    CHECK(host_diagnostic_service_poll(
              &service,
              100U + (HOST_DIAGNOSTIC_STREAM_MAX_RETRIES + 1U) *
                         HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS,
              30U, &fragment, &has_frame) == HOST_PROTOCOL_RESULT_TIMEOUT);
    CHECK(!has_frame);
    CHECK(!host_diagnostic_service_stream_active(&service));
    CHECK(host_diagnostic_service_stream_state(&service) ==
          HOST_DIAGNOSTIC_STREAM_ABORTED);
    CHECK(send_ack(&service, 31U, stream_id, HOST_DIAGNOSTIC_ACK_ABORT,
                   0xFFFFU, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    return 0;
}

static int test_nack_and_explicit_clear(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct host_protocol_frame fragment;
    uint16_t stream_id;
    uint16_t result;
    bool has_response;
    bool has_frame;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    request(&request_frame, 40U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = 0x02U;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &stream_id) == HOST_PROTOCOL_OK);
    CHECK(host_diagnostic_service_build_current_frame(&service, 41U, 0U,
                                                      &fragment) ==
          HOST_PROTOCOL_OK);
    CHECK(send_ack(&service, 42U, stream_id, HOST_DIAGNOSTIC_ACK_NACK,
                   0U, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_diagnostic_service_poll(&service, 1U, 43U, &fragment,
                                       &has_frame) == HOST_PROTOCOL_OK);
    CHECK(has_frame);
    CHECK(host_protocol_payload_read_u16(fragment.payload,
                                         fragment.payload_length, 4U,
                                         &result) == HOST_PROTOCOL_OK);
    CHECK(result == 0U);
    CHECK(send_ack(&service, 44U, stream_id, HOST_DIAGNOSTIC_ACK_ABORT,
                   0xFFFFU, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);

    /* CLEAR_TRANSFER explicitly terminates a pending unsolicited stream. */
    request(&request_frame, 45U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = 0x02U;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &stream_id) == HOST_PROTOCOL_OK);
    request(&request_frame, 46U, HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH);
    request_frame.payload[0] = (uint8_t)(stream_id & 0xFFU);
    request_frame.payload[1] = (uint8_t)(stream_id >> 8U);
    request_frame.payload[2] = 0U;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_diagnostic_service_stream_state(&service) ==
          HOST_DIAGNOSTIC_STREAM_ABORTED);
    return 0;
}

static int test_empty_storage_and_clear_lifecycle(void)
{
    struct flash_mock flash;
    struct diagnostics_storage storage;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    uint16_t result;
    uint16_t value;
    bool has_response;

    memset(&flash, 0xFF, sizeof(flash));
    storage.ops = &g_storage_ops;
    storage.context = &flash;
    storage.capacity = sizeof(flash.bytes);
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);

    request(&request_frame, 80U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = HOST_DIAGNOSTIC_RECORD_KIND_EVENT;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &value) == HOST_PROTOCOL_OK);
    CHECK(value == 0U);
    CHECK(response.payload[8] == HOST_DIAGNOSTIC_STORAGE_EMPTY);
    CHECK(!host_diagnostic_service_stream_active(&service));

    {
        struct diagnostics_event event = {0};
        event.type = DIAGNOSTICS_EVENT_RESET;
        event.code = 0x44U;
        CHECK(diagnostics_record_event(&diagnostics, &event) == DIAGNOSTICS_OK);
    }
    request(&request_frame, 81U, HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH);
    request_frame.payload[0] = 0U;
    request_frame.payload[1] = 0U;
    request_frame.payload[2] = TEST_REQUEST_CLEAR;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_CLEAR_PENDING);
    CHECK(diagnostics_clear_is_unconfirmed(&diagnostics));

    request_frame.sequence = 82U;
    request_frame.payload[2] = TEST_CANCEL_CLEAR;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(!diagnostics_clear_is_unconfirmed(&diagnostics));
    CHECK(diagnostics_event_count(&diagnostics) == 1U);
    return 0;
}

static int test_confirm_clear_preserves_new_event_announcement(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct host_protocol_frame announcement;
    struct diagnostics_event event = {0};
    uint16_t result;
    bool has_response;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    host_diagnostic_service_note_valid_heartbeat(&service);
    CHECK(host_diagnostic_service_build_announcement(&service, 90U, 1000U,
                                                     &announcement) ==
          HOST_PROTOCOL_OK);

    request(&request_frame, 91U, HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH);
    request_frame.payload[0] = 0U;
    request_frame.payload[1] = 0U;
    request_frame.payload[2] = TEST_REQUEST_CLEAR;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_CLEAR_PENDING);

    event.type = DIAGNOSTICS_EVENT_HOST_DISCONNECT;
    event.code = 0x55U;
    CHECK(diagnostics_record_event(&diagnostics, &event) == DIAGNOSTICS_OK);
    host_diagnostic_service_note_valid_heartbeat(&service);
    CHECK(host_diagnostic_service_has_announcement(&service));

    request_frame.sequence = 92U;
    request_frame.payload[2] = TEST_CONFIRM_CLEAR;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_BUSY);
    CHECK(diagnostics_clear_is_unconfirmed(&diagnostics));
    CHECK(host_diagnostic_service_has_announcement(&service));
    return 0;
}

static int test_stale_cancel_does_not_acknowledge_new_event(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct diagnostics_worker worker;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct diagnostics_event event = {0};
    uint16_t result;
    bool has_response = false;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    diagnostics_worker_init(&worker, &diagnostics);
    host_diagnostic_service_bind_worker(&service, &worker);

    /* Queue CANCEL for event A. */
    request(&request_frame, 93U, HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH);
    request_frame.payload[0] = 0U;
    request_frame.payload[1] = 0U;
    request_frame.payload[2] = TEST_CANCEL_CLEAR;
    CHECK(host_diagnostic_service_handle(&service, &request_frame, &response,
                                         &has_response, 2000U) == HOST_PROTOCOL_OK);
    CHECK(!has_response);
    CHECK(service.persistence_pending);

    /* Append event B before the worker applies the old CANCEL. */
    event.type = DIAGNOSTICS_EVENT_HOST_DISCONNECT;
    event.code = 0x66U;
    CHECK(diagnostics_record_event(&diagnostics, &event) == DIAGNOSTICS_OK);
    CHECK(diagnostics_worker_step(&worker) == DIAGNOSTICS_OK);
    CHECK(host_diagnostic_service_poll_persistence(&service, &response,
                                                   &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(diagnostics_clear_is_unconfirmed(&diagnostics));
    return 0;
}

static int test_ack_complete_abort_require_sentinel(void)
{
    struct flash_mock flash;
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct host_protocol_frame request_frame;
    struct host_protocol_frame response;
    struct host_protocol_frame fragment;
    uint16_t stream_id;
    uint16_t result;
    bool has_response;

    CHECK(init_test_diagnostics(&flash, &diagnostics));
    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    request(&request_frame, 100U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    request_frame.payload[0] = HOST_DIAGNOSTIC_RECORD_KIND_EVENT;
    request_frame.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &request_frame, &response,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(response.payload,
                                         response.payload_length, 2U,
                                         &stream_id) == HOST_PROTOCOL_OK);
    CHECK(host_diagnostic_service_build_current_frame(&service, 101U, 0U,
                                                      &fragment) ==
          HOST_PROTOCOL_OK);

    CHECK(send_ack(&service, 102U, stream_id,
                   HOST_DIAGNOSTIC_ACK_COMPLETE, 0U, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    CHECK(host_diagnostic_service_stream_active(&service));
    CHECK(send_ack(&service, 103U, stream_id,
                   HOST_DIAGNOSTIC_ACK_ABORT, 0U, &response));
    CHECK(get_result(&response, &result));
    CHECK(result == HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    CHECK(host_diagnostic_service_stream_active(&service));
    return 0;
}


int main(void)
{
    struct flash_mock flash;
    const struct diagnostics_storage_ops ops = {
        flash_read, flash_write, flash_erase, NULL
    };
    const struct diagnostics_storage storage = {
        &ops, &flash, sizeof(flash.bytes)
    };
    struct diagnostics diagnostics;
    struct host_diagnostic_service service;
    struct diagnostics_event event;
    struct host_protocol_frame req, resp, announcement;
    bool has_response = false;
    uint16_t result;

    memset(&flash, 0xFF, sizeof(flash));
    CHECK(diagnostics_init(&diagnostics, &storage) == DIAGNOSTICS_OK);
    memset(&event, 0, sizeof(event));
    event.type = DIAGNOSTICS_EVENT_RESET;
    event.code = 0x1234U;
    event.timestamp_ms = 99U;
    CHECK(diagnostics_record_event(&diagnostics, &event) == DIAGNOSTICS_OK);
    CHECK(diagnostics_clear_is_unconfirmed(&diagnostics));

    host_diagnostic_service_init(&service, &diagnostics);
    struct diagnostics_worker worker;
    diagnostics_worker_init(&worker,&diagnostics);
    host_diagnostic_service_bind_worker(&service,&worker);
    host_diagnostic_service_note_valid_heartbeat(&service);
    CHECK(host_diagnostic_service_has_announcement(&service));
    CHECK(host_diagnostic_service_build_announcement(&service, 0x8000U, 1000U,
                                                     &announcement) ==
          HOST_PROTOCOL_OK);
    CHECK(announcement.type == HOST_PROTOCOL_TYPE_DIAGNOSTIC);
    CHECK(host_protocol_validate_frame(&announcement) == HOST_PROTOCOL_OK);
    CHECK(host_diagnostic_service_has_announcement(&service));
    host_diagnostic_service_mark_announcement_sent(&service);
    CHECK(!host_diagnostic_service_has_announcement(&service));

    request(&req, 1U, HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH);
    req.payload[0] = 0x02U;
    req.payload[1] = HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED;
    CHECK(test_handle_and_flush(&service, &req, &resp,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(resp.payload_length == HOST_PROTOCOL_REBOOT_DIAGNOSTIC_RESPONSE_LENGTH);
    CHECK(host_protocol_validate_frame(&resp) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(resp.payload, resp.payload_length,
                                         0U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);

    request(&req, 2U, HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_ACK_REQUEST_LENGTH);
    CHECK(host_protocol_payload_read_u16(resp.payload, resp.payload_length,
                                         2U, &result) == HOST_PROTOCOL_OK);
    req.payload[0] = resp.payload[2];
    req.payload[1] = resp.payload[3];
    req.payload[2] = 0x02U;
    req.payload[3] = 0xFFU;
    req.payload[4] = 0xFFU;
    CHECK(test_handle_and_flush(&service, &req, &resp,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(resp.payload, resp.payload_length,
                                         0U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);

    request(&req, 3U, HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC,
            HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH);
    req.payload[0] = 0U;
    req.payload[1] = 0U;
    req.payload[2] = 0x02U;
    CHECK(test_handle_and_flush(&service, &req, &resp,
                                         &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(resp.payload, resp.payload_length,
                                         0U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(!diagnostics_clear_is_unconfirmed(&diagnostics));

    CHECK(test_fragment_stream_and_ack_order() == 0);
    CHECK(test_repeated_heartbeat_and_get_reuses_stream() == 0);
    CHECK(test_invalid_diagnostic_parameters() == 0);
    CHECK(test_timeout_retry_and_abort() == 0);
    CHECK(test_nack_and_explicit_clear() == 0);
    CHECK(test_empty_storage_and_clear_lifecycle() == 0);
    CHECK(test_confirm_clear_preserves_new_event_announcement() == 0);
    CHECK(test_stale_cancel_does_not_acknowledge_new_event() == 0);
    CHECK(test_ack_complete_abort_require_sentinel() == 0);

    puts("host diagnostic service tests passed");
    return 0;
}
