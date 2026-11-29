#include "host_diagnostic_service.h"

#include <string.h>

#define HOST_DIAGNOSTIC_STORAGE_READY       0x01U
#define HOST_DIAGNOSTIC_CLEAR_TRANSFER      0x00U
#define HOST_DIAGNOSTIC_REQUEST_CLEAR       0x01U
#define HOST_DIAGNOSTIC_CONFIRM_CLEAR       0x02U
#define HOST_DIAGNOSTIC_CANCEL_CLEAR        0x03U
#define HOST_DIAGNOSTIC_ALL_FRAGMENTS       0xFFFFU

static uint16_t map_diagnostics_result(int result)
{
    switch (result) {
    case DIAGNOSTICS_OK:
        return HOST_PROTOCOL_RESULT_OK;
    case DIAGNOSTICS_ERR_NOT_INITIALIZED:
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    case DIAGNOSTICS_ERR_NOT_FOUND:
        return HOST_PROTOCOL_RESULT_BUSY;
    case DIAGNOSTICS_ERR_STORAGE:
        return HOST_PROTOCOL_RESULT_STORAGE;
    case DIAGNOSTICS_ERR_RANGE:
    case DIAGNOSTICS_ERR_INVALID:
    default:
        return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    }
}

static int set_result(struct host_protocol_frame *frame, uint16_t result)
{
    frame->payload_length = HOST_PROTOCOL_RESULT_PAYLOAD_LENGTH;
    return host_protocol_payload_write_u16(frame->payload,
                                           frame->payload_length,
                                           0U, result);
}

static uint32_t crc32_ieee(const uint8_t *data, size_t length)
{
    uint32_t crc = UINT32_C(0xFFFFFFFF);
    size_t index;
    unsigned int bit;

    if (data == NULL) {
        return 0U;
    }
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

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static int get_latest_event_sequence(const struct diagnostics *diagnostics,
                                     uint32_t *sequence)
{
    struct diagnostics_event event;
    int ret;

    if (diagnostics == NULL || sequence == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (diagnostics_event_count(diagnostics) == 0U) {
        return HOST_PROTOCOL_RESULT_BUSY;
    }
    ret = diagnostics_get_event(diagnostics, 0U, &event);
    if (ret != DIAGNOSTICS_OK) {
        return map_diagnostics_result(ret);
    }
    *sequence = event.sequence;
    return HOST_PROTOCOL_OK;
}

static void finish_stream_announcement(
    struct host_diagnostic_service *service)
{
    if (service != NULL &&
        (!service->announcement_sequence_valid ||
         service->announcement_event_sequence == service->stream_event_sequence)) {
        service->announcement_pending = false;
    }
}

static uint16_t allocate_stream_id(struct host_diagnostic_service *service)
{
    uint16_t stream_id;

    stream_id = service->next_stream_id;
    if (stream_id == 0U) {
        stream_id = 1U;
    }
    service->next_stream_id = (uint16_t)(stream_id + 1U);
    if (service->next_stream_id == 0U) {
        service->next_stream_id = 1U;
    }
    service->active_stream_id = stream_id;
    return stream_id;
}

static int append_u8(uint8_t *data, size_t capacity, size_t *offset,
                     uint8_t value)
{
    if (data == NULL || offset == NULL || *offset >= capacity) {
        return HOST_PROTOCOL_ERR_BUFFER_TOO_SMALL;
    }
    data[*offset] = value;
    ++*offset;
    return HOST_PROTOCOL_OK;
}

static int append_u16(uint8_t *data, size_t capacity, size_t *offset,
                      uint16_t value)
{
    int ret;

    ret = append_u8(data, capacity, offset, (uint8_t)(value & 0xFFU));
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, offset,
                        (uint8_t)((value >> 8U) & 0xFFU));
    }
    return ret;
}

static int append_u32(uint8_t *data, size_t capacity, size_t *offset,
                      uint32_t value)
{
    int ret = HOST_PROTOCOL_OK;
    unsigned int shift;

    for (shift = 0U; shift < 32U && ret == HOST_PROTOCOL_OK; shift += 8U) {
        ret = append_u8(data, capacity, offset, (uint8_t)(value >> shift));
    }
    return ret;
}

static int append_u64(uint8_t *data, size_t capacity, size_t *offset,
                      uint64_t value)
{
    int ret = HOST_PROTOCOL_OK;
    unsigned int shift;

    for (shift = 0U; shift < 64U && ret == HOST_PROTOCOL_OK; shift += 8U) {
        ret = append_u8(data, capacity, offset, (uint8_t)(value >> shift));
    }
    return ret;
}

static int append_axis_status(uint8_t *data, size_t capacity, size_t *offset,
                              const struct diagnostics_axis_status *axis)
{
    int ret;

    ret = append_u32(data, capacity, offset, axis->valid_fields);
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, axis->state_flags);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, axis->alarm_code);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u64(data, capacity, offset, (uint64_t)axis->position);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, (uint32_t)axis->velocity);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, (uint32_t)axis->current);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, (uint32_t)axis->temperature);
    }
    return ret;
}

static int append_dc_status(uint8_t *data, size_t capacity, size_t *offset,
                            const struct diagnostics_dc_status *status)
{
    int ret;

    /* Schema 2 axis-4 history has no measured-RPM field.  The six fields
     * below are serialized explicitly, so reserved/live-status slots cannot
     * accidentally be copied into the persistent diagnostic representation. */
    ret = append_u32(data, capacity, offset, status->valid_fields);
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, status->state_flags);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, status->target_rpm);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, status->voltage_mV);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, status->fault_code);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, status->snapshot_age_ms);
    }
    return ret;
}

static int append_motion_command(uint8_t *data, size_t capacity,
                                 size_t *offset,
                                 const struct diagnostics_motion_command *cmd)
{
    int ret;

    ret = append_u32(data, capacity, offset, cmd->sequence);
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, cmd->timestamp_ms);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, offset, cmd->axis);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, offset, cmd->type);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u16(data, capacity, offset, 0U);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u64(data, capacity, offset, (uint64_t)cmd->position);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, (uint32_t)cmd->velocity);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, cmd->acceleration);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, cmd->deceleration);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, (uint32_t)cmd->result);
    }
    return ret;
}

static int append_event(uint8_t *data, size_t capacity, size_t *offset,
                        const struct diagnostics_event *event)
{
    int ret;

    ret = append_u32(data, capacity, offset, event->sequence);
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, event->timestamp_ms);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, offset, event->type);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, offset, event->axis == DIAGNOSTICS_AXIS_NONE ? 0U : event->axis);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u16(data, capacity, offset, 0U);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, event->code);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, offset, (uint32_t)event->detail);
    }
    return ret;
}

/*
 * Serialize one immutable snapshot.  All integer fields are little endian.
 * The stream data is intentionally self-describing enough for a host decoder:
 * sequence, axis count/status, axis-4 DC status, aux status, motion
 * count/records, and event count/records.  Records are ordered newest first
 * through the diagnostics
 * age-based accessors.
 */
static int build_stream_data(const struct diagnostics *diagnostics,
                             uint8_t *data, size_t capacity,
                             uint16_t *data_length, uint32_t *event_sequence,
                             uint32_t now_ms)
{
    struct diagnostics_state state;
    struct diagnostics_motion_command motion;
    struct diagnostics_event event;
    size_t offset = 0U;
    size_t index;
    int ret;

    if (diagnostics == NULL || data == NULL || data_length == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    ret = diagnostics_get_state_at(diagnostics, now_ms, &state);
    if (ret != DIAGNOSTICS_OK) {
        return map_diagnostics_result(ret);
    }

    if (state.motion_history_count > 2U || state.event_history_count > 8U)
        return HOST_PROTOCOL_RESULT_STORAGE;
    *event_sequence = state.event_history_count ?
        state.event_history[(state.event_history_head + 7U) % 8U].sequence : 0U;
    ret = append_u32(data, capacity, &offset, state.sequence);
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, &offset, DIAGNOSTICS_LOGICAL_AXIS_COUNT);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, &offset, state.clear_unconfirmed);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, &offset, state.clear_confirmed);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, &offset, state.clear_requested);
    }
    for (index = 0U; index < DIAGNOSTICS_AXIS_COUNT && ret == HOST_PROTOCOL_OK;
         ++index) {
        ret = append_axis_status(data, capacity, &offset, &state.axes[index]);
    }
    if (ret == HOST_PROTOCOL_OK) {
        /* Axis 4 follows the three RS485 axis records and precedes aux I/O.
         * This is the Schema 2 body offset 104..127. */
        ret = append_dc_status(data, capacity, &offset, &state.dc);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, &offset, state.aux_io.input_bits);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, &offset, state.aux_io.output_bits);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u32(data, capacity, &offset, state.aux_io.fault_bits);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, &offset, state.motion_history_count);
    }
    for (index = 0U;
         index < state.motion_history_count && ret == HOST_PROTOCOL_OK;
         ++index) {
        motion = state.motion_history[(state.motion_history_head +
            DIAGNOSTICS_MOTION_HISTORY_CAPACITY - 1U - index) % DIAGNOSTICS_MOTION_HISTORY_CAPACITY];
        ret = append_motion_command(data, capacity, &offset, &motion);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = append_u8(data, capacity, &offset, state.event_history_count);
    }
    for (index = 0U;
         index < state.event_history_count && ret == HOST_PROTOCOL_OK;
         ++index) {
        event = state.event_history[(state.event_history_head +
            DIAGNOSTICS_EVENT_HISTORY_CAPACITY - 1U - index) % DIAGNOSTICS_EVENT_HISTORY_CAPACITY];
        ret = append_event(data, capacity, &offset, &event);
    }

    if (ret == HOST_PROTOCOL_OK) {
        size_t body_length = offset;

        if (body_length > (size_t)UINT16_MAX -
                          HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH) {
            ret = HOST_PROTOCOL_ERR_BUFFER_TOO_SMALL;
        } else {
            ret = append_u32(data, capacity, &offset,
                             HOST_DIAGNOSTIC_BLOB_MAGIC);
            if (ret == HOST_PROTOCOL_OK) {
                ret = append_u16(data, capacity, &offset,
                                 HOST_DIAGNOSTIC_BLOB_SCHEMA_VERSION);
            }
            if (ret == HOST_PROTOCOL_OK) {
                ret = append_u16(data, capacity, &offset,
                                 (uint16_t)(body_length +
                                            HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH));
            }
            if (ret == HOST_PROTOCOL_OK) {
                ret = append_u32(data, capacity, &offset,
                                 crc32_ieee(data, body_length));
            }
            if (ret == HOST_PROTOCOL_OK) {
                *data_length = (uint16_t)offset;
            }
        }
    }
    return ret;
}

static uint16_t calculate_total_fragments(uint16_t data_length)
{
    uint32_t total;

    total = ((uint32_t)data_length + HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX - 1U) /
            HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX;
    if (total == 0U) {
        total = 1U;
    }
    return (uint16_t)total;
}

static void reset_stream_transfer(struct host_diagnostic_service *service,
                                  uint8_t state)
{
    service->stream_state = state;
    service->stream_fragment_sent = 0U;
    service->stream_retry_count = 0U;
    service->stream_fragment_index = 0U;
    service->stream_total_fragments = 0U;
    service->stream_data_length = 0U;
    service->stream_last_tx_ms = 0U;
}

static int start_stream(struct host_diagnostic_service *service, uint32_t now_ms)
{
    uint32_t event_sequence;
    int ret;

    if (service == NULL || service->diagnostics == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (service->stream_state == HOST_DIAGNOSTIC_STREAM_WAITING_ACK) {
        return HOST_PROTOCOL_OK;
    }
    ret = build_stream_data(service->diagnostics, service->stream_data,
                            sizeof(service->stream_data),
                            &service->stream_data_length, &event_sequence,
                            now_ms);
    if (ret != HOST_PROTOCOL_OK) {
        reset_stream_transfer(service, HOST_DIAGNOSTIC_STREAM_ABORTED);
        return ret;
    }
    (void)allocate_stream_id(service);
    service->stream_total_fragments =
        calculate_total_fragments(service->stream_data_length);
    service->stream_crc32 = read_u32_le(
        &service->stream_data[service->stream_data_length -
                             sizeof(uint32_t)]);
    service->stream_event_sequence = event_sequence;
    if (!service->announcement_sequence_valid) {
        service->announcement_event_sequence = event_sequence;
        service->announcement_sequence_valid = true;
    }
    service->stream_state = HOST_DIAGNOSTIC_STREAM_WAITING_ACK;
    service->stream_fragment_sent = 0U;
    service->stream_retry_count = 0U;
    service->stream_fragment_index = 0U;
    service->stream_last_tx_ms = 0U;
    return HOST_PROTOCOL_OK;
}

static int fill_current_frame(struct host_diagnostic_service *service,
                              uint16_t sequence,
                              uint32_t now_ms,
                              struct host_protocol_frame *frame)
{
    size_t offset;
    uint16_t data_length;
    uint8_t flags;
    int ret;

    if (service == NULL || frame == NULL ||
        service->stream_state != HOST_DIAGNOSTIC_STREAM_WAITING_ACK ||
        service->stream_fragment_index >= service->stream_total_fragments) {
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    offset = (size_t)service->stream_fragment_index *
             HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX;
    data_length = (uint16_t)(service->stream_data_length - offset);
    if (data_length > HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX) {
        data_length = HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX;
    }
    flags = HOST_DIAGNOSTIC_FLAG_FROM_STORAGE;
    if (service->stream_fragment_index == 0U) {
        flags = (uint8_t)(flags | HOST_DIAGNOSTIC_FLAG_FIRST);
    }
    if ((uint32_t)service->stream_fragment_index + 1U ==
        service->stream_total_fragments) {
        flags = (uint8_t)(flags | HOST_DIAGNOSTIC_FLAG_LAST);
    }

    host_protocol_frame_init(frame, HOST_PROTOCOL_TYPE_DIAGNOSTIC, sequence,
                             HOST_PROTOCOL_DIAGNOSTIC_COMMAND, 0U);
    frame->payload_length = (uint16_t)(HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH +
                                       data_length);
    memset(frame->payload, 0, frame->payload_length);
    ret = host_protocol_payload_write_u8(frame->payload, frame->payload_length,
                                         0U, HOST_DIAGNOSTIC_VERSION);
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(frame->payload,
                                             frame->payload_length, 1U, flags);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u16(frame->payload,
                                              frame->payload_length, 2U,
                                              service->active_stream_id);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u16(frame->payload,
                                              frame->payload_length, 4U,
                                              service->stream_fragment_index);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u16(frame->payload,
                                              frame->payload_length, 6U,
                                              service->stream_total_fragments);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(frame->payload,
                                             frame->payload_length, 8U,
                                             HOST_DIAGNOSTIC_RECORD_KIND_EVENT);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(frame->payload,
                                             frame->payload_length, 9U,
                                             (uint8_t)data_length);
    }
    if (ret == HOST_PROTOCOL_OK && data_length != 0U) {
        memcpy(&frame->payload[HOST_PROTOCOL_DIAGNOSTIC_HEADER_LENGTH],
               &service->stream_data[offset], data_length);
    }
    if (ret == HOST_PROTOCOL_OK) {
        service->stream_fragment_sent = 1U;
        service->stream_last_tx_ms = now_ms;
    }
    return ret;
}

void host_diagnostic_service_init(struct host_diagnostic_service *service,
                                  struct diagnostics *diagnostics)
{
    if (service == NULL) {
        return;
    }
    memset(service, 0, sizeof(*service));
    service->diagnostics = diagnostics;
    service->persistence_token = UINT32_C(0x80000000);
    service->persistence_generation = 1U;
    service->next_stream_id = 1U;
    service->stream_state = HOST_DIAGNOSTIC_STREAM_IDLE;
    service->announcement_pending = false;
    service->announcement_sequence_valid = false;
}

void host_diagnostic_service_note_valid_heartbeat(
    struct host_diagnostic_service *service)
{
    if (service == NULL) {
        return;
    }
    service->heartbeat_seen = true;
    if (service->diagnostics == NULL ||
        diagnostics_event_count(service->diagnostics) == 0U ||
        !diagnostics_clear_is_unconfirmed(service->diagnostics)) {
        service->announcement_pending = false;
        service->announcement_sequence_valid = false;
        return;
    }
    {
        uint32_t event_sequence;
        if (get_latest_event_sequence(service->diagnostics, &event_sequence) !=
            HOST_PROTOCOL_OK) {
            service->announcement_pending = false;
            return;
        }
        if (!service->announcement_sequence_valid ||
            service->announcement_event_sequence != event_sequence) {
            service->announcement_event_sequence = event_sequence;
            service->announcement_sequence_valid = true;
            service->announcement_pending = true;
        }
    }
}

bool host_diagnostic_service_has_announcement(
    const struct host_diagnostic_service *service)
{
    return service != NULL && service->heartbeat_seen &&
           service->announcement_pending;
}

void host_diagnostic_service_mark_announcement_sent(
    struct host_diagnostic_service *service)
{
    if (service != NULL) {
        finish_stream_announcement(service);
    }
}

int host_diagnostic_service_build_announcement(
    struct host_diagnostic_service *service,
    uint16_t sequence,
    uint32_t now_ms,
    struct host_protocol_frame *frame)
{
    int ret;

    if (service == NULL || frame == NULL || service->diagnostics == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (!host_diagnostic_service_has_announcement(service)) {
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    ret = start_stream(service, now_ms);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (service->announcement_sequence_valid &&
        service->announcement_event_sequence != service->stream_event_sequence) {
        return HOST_PROTOCOL_RESULT_BUSY;
    }
    return fill_current_frame(service, sequence, 0U, frame);
}

int host_diagnostic_service_build_current_frame(
    struct host_diagnostic_service *service,
    uint16_t sequence,
    uint32_t now_ms,
    struct host_protocol_frame *frame)
{
    return fill_current_frame(service, sequence, now_ms, frame);
}

int host_diagnostic_service_poll(
    struct host_diagnostic_service *service,
    uint32_t now_ms,
    uint16_t sequence,
    struct host_protocol_frame *frame,
    bool *has_frame)
{
    uint32_t elapsed;

    if (service == NULL || frame == NULL || has_frame == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    *has_frame = false;
    if (service->stream_state != HOST_DIAGNOSTIC_STREAM_WAITING_ACK) {
        return HOST_PROTOCOL_OK;
    }

    /* ACK_NEXT/NACK leaves the selected fragment unsent. Send it on the next
     * poll; timeout/retry accounting applies only after a frame was emitted. */
    if (service->stream_fragment_sent == 0U) {
        if (fill_current_frame(service, sequence, now_ms, frame) !=
            HOST_PROTOCOL_OK) {
            service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
            finish_stream_announcement(service);
            return HOST_PROTOCOL_ERR_INVALID_COMMAND;
        }
        *has_frame = true;
        return HOST_PROTOCOL_OK;
    }

    elapsed = now_ms - service->stream_last_tx_ms;
    if (elapsed < HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS) {
        return HOST_PROTOCOL_OK;
    }
    if (service->stream_retry_count >= HOST_DIAGNOSTIC_STREAM_MAX_RETRIES) {
        service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
        service->stream_fragment_sent = 0U;
        finish_stream_announcement(service);
        return HOST_PROTOCOL_RESULT_TIMEOUT;
    }
    ++service->stream_retry_count;
    if (fill_current_frame(service, sequence, now_ms, frame) != HOST_PROTOCOL_OK) {
        service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
        service->stream_fragment_sent = 0U;
        finish_stream_announcement(service);
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    *has_frame = true;
    return HOST_PROTOCOL_OK;
}

bool host_diagnostic_service_stream_active(
    const struct host_diagnostic_service *service)
{
    return service != NULL &&
           service->stream_state == HOST_DIAGNOSTIC_STREAM_WAITING_ACK;
}

enum host_diagnostic_stream_state host_diagnostic_service_stream_state(
    const struct host_diagnostic_service *service)
{
    if (service == NULL) {
        return HOST_DIAGNOSTIC_STREAM_ABORTED;
    }
    return (enum host_diagnostic_stream_state)service->stream_state;
}

uint16_t host_diagnostic_service_stream_id(
    const struct host_diagnostic_service *service)
{
    return service == NULL ? 0U : service->active_stream_id;
}

uint16_t host_diagnostic_service_current_fragment(
    const struct host_diagnostic_service *service)
{
    return service == NULL ? 0U : service->stream_fragment_index;
}

uint16_t host_diagnostic_service_total_fragments(
    const struct host_diagnostic_service *service)
{
    return service == NULL ? 0U : service->stream_total_fragments;
}

uint32_t host_diagnostic_service_stream_crc32(
    const struct host_diagnostic_service *service)
{
    return service == NULL ? 0U : service->stream_crc32;
}

bool host_diagnostic_service_is_command(uint8_t command)
{
    return command == HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC ||
           command == HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC ||
           command == HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC;
}

static int handle_ack(struct host_diagnostic_service *service,
                      const struct host_protocol_frame *request,
                      struct host_protocol_frame *response)
{
    uint16_t stream_id;
    uint16_t fragment_index;
    uint8_t ack_kind;

    (void)host_protocol_payload_read_u16(request->payload,
                                         request->payload_length, 0U,
                                         &stream_id);
    (void)host_protocol_payload_read_u8(request->payload,
                                        request->payload_length, 2U,
                                        &ack_kind);
    (void)host_protocol_payload_read_u16(request->payload,
                                         request->payload_length, 3U,
                                         &fragment_index);
    if (stream_id == 0U || stream_id != service->active_stream_id ||
        ack_kind > HOST_DIAGNOSTIC_ACK_ABORT) {
        return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    }

    /* COMPLETE and ABORT use only the explicit whole-stream sentinel. */
    if ((ack_kind == HOST_DIAGNOSTIC_ACK_COMPLETE ||
         ack_kind == HOST_DIAGNOSTIC_ACK_ABORT) &&
        fragment_index != HOST_DIAGNOSTIC_ALL_FRAGMENTS) {
        return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    }
    if (ack_kind == HOST_DIAGNOSTIC_ACK_NEXT &&
        fragment_index > service->stream_total_fragments) {
        return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    }
    if (ack_kind == HOST_DIAGNOSTIC_ACK_NACK &&
        fragment_index >= service->stream_total_fragments) {
        return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    }

    if (ack_kind == HOST_DIAGNOSTIC_ACK_ABORT) {
        service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
        service->stream_fragment_sent = 0U;
        finish_stream_announcement(service);
        return set_result(response, HOST_PROTOCOL_RESULT_OK);
    }
    if (service->stream_state == HOST_DIAGNOSTIC_STREAM_COMPLETE) {
        /* Late duplicate ACKs are idempotent and never start another stream. */
        return set_result(response, HOST_PROTOCOL_RESULT_OK);
    }
    if (service->stream_state != HOST_DIAGNOSTIC_STREAM_WAITING_ACK) {
        return set_result(response, HOST_PROTOCOL_RESULT_BUSY);
    }

    if (ack_kind == HOST_DIAGNOSTIC_ACK_COMPLETE) {
        service->stream_state = HOST_DIAGNOSTIC_STREAM_COMPLETE;
        service->stream_fragment_sent = 0U;
        finish_stream_announcement(service);
        return set_result(response, HOST_PROTOCOL_RESULT_OK);
    }

    if (ack_kind == HOST_DIAGNOSTIC_ACK_NACK) {
        if (service->stream_retry_count >= HOST_DIAGNOSTIC_STREAM_MAX_RETRIES) {
            service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
            service->stream_fragment_sent = 0U;
            finish_stream_announcement(service);
            return set_result(response, HOST_PROTOCOL_RESULT_TIMEOUT);
        }
        /* Rewind to the requested fragment; the immutable stream buffer allows
         * retransmission without creating a new stream or snapshot. */
        service->stream_fragment_index = fragment_index;
        ++service->stream_retry_count;
        service->stream_fragment_sent = 0U;
        service->stream_last_tx_ms = 0U;
        return set_result(response, HOST_PROTOCOL_RESULT_OK);
    }

    /* ACK_NEXT(n) confirms [0,n) and makes n the next fragment to send. */
    if (fragment_index < service->stream_fragment_index) {
        /* Duplicate/late cumulative ACK: already covered by [0,current). */
        return set_result(response, HOST_PROTOCOL_RESULT_OK);
    }
    if (fragment_index == service->stream_fragment_index) {
        /* Idempotent repeat before the current fragment is acknowledged. */
        return set_result(response, HOST_PROTOCOL_RESULT_OK);
    }
    if (fragment_index != (uint16_t)(service->stream_fragment_index + 1U) ||
        service->stream_fragment_sent == 0U) {
        return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
    }

    service->stream_fragment_index = fragment_index;
    service->stream_fragment_sent = 0U;
    service->stream_retry_count = 0U;
    service->stream_last_tx_ms = 0U;
    if (fragment_index == service->stream_total_fragments) {
        service->stream_state = HOST_DIAGNOSTIC_STREAM_COMPLETE;
        finish_stream_announcement(service);
    }
    return set_result(response, HOST_PROTOCOL_RESULT_OK);
}

int host_diagnostic_service_handle(
    struct host_diagnostic_service *service,
    const struct host_protocol_frame *request,
    struct host_protocol_frame *response,
    bool *has_response,
    uint32_t now_ms)
{
    uint16_t stream_id;
    uint8_t record_kind;
    uint8_t scope;
    uint8_t clear_action;
    int ret;

    if (service == NULL || request == NULL || response == NULL ||
        has_response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    *has_response = false;
    if (!host_diagnostic_service_is_command(request->command) ||
        request->type != HOST_PROTOCOL_TYPE_REQUEST ||
        host_protocol_validate_frame(request) != HOST_PROTOCOL_OK) {
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    host_protocol_frame_init(response, HOST_PROTOCOL_TYPE_RESPONSE,
                             request->sequence, request->command, 0U);
    *has_response = true;
    if (service->diagnostics == NULL) {
        return set_result(response, HOST_PROTOCOL_RESULT_NOT_CONFIGURED);
    }

    switch (request->command) {
    case HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC:
        (void)host_protocol_payload_read_u8(request->payload,
                                            request->payload_length, 0U,
                                            &record_kind);
        (void)host_protocol_payload_read_u8(request->payload,
                                            request->payload_length, 1U,
                                            &scope);
        if (record_kind != HOST_DIAGNOSTIC_RECORD_KIND_EVENT ||
            scope != HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED) {
            return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
        }
        /* An initialized store with no valid event is a successful empty
         * query, not BUSY and not a fabricated zero-filled stream. */
        if (diagnostics_event_count(service->diagnostics) == 0U) {
            response->payload_length =
                HOST_PROTOCOL_REBOOT_DIAGNOSTIC_RESPONSE_LENGTH;
            ret = host_protocol_payload_write_u16(
                response->payload, response->payload_length, 0U,
                HOST_PROTOCOL_RESULT_OK);
            if (ret == HOST_PROTOCOL_OK) {
                ret = host_protocol_payload_write_u16(
                    response->payload, response->payload_length, 2U, 0U);
            }
            if (ret == HOST_PROTOCOL_OK) {
                ret = host_protocol_payload_write_u16(
                    response->payload, response->payload_length, 4U, 0U);
            }
            if (ret == HOST_PROTOCOL_OK) {
                ret = host_protocol_payload_write_u16(
                    response->payload, response->payload_length, 6U, 0U);
            }
            if (ret == HOST_PROTOCOL_OK) {
                ret = host_protocol_payload_write_u8(
                    response->payload, response->payload_length, 8U,
                    HOST_DIAGNOSTIC_STORAGE_EMPTY);
            }
            return ret;
        }
        ret = start_stream(service, now_ms);
        if (ret != HOST_PROTOCOL_OK) {
            return set_result(response, (uint16_t)ret);
        }
        finish_stream_announcement(service);
        response->payload_length = HOST_PROTOCOL_REBOOT_DIAGNOSTIC_RESPONSE_LENGTH;
        ret = host_protocol_payload_write_u16(response->payload,
                                              response->payload_length, 0U,
                                              HOST_PROTOCOL_RESULT_OK);
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u16(response->payload,
                                                  response->payload_length, 2U,
                                                  service->active_stream_id);
        }
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u16(response->payload,
                                                  response->payload_length, 4U,
                                                  service->stream_total_fragments);
        }
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u16(response->payload,
                                                  response->payload_length, 6U,
                                                  service->stream_data_length);
        }
        if (ret == HOST_PROTOCOL_OK) {
            ret = host_protocol_payload_write_u8(response->payload,
                                                 response->payload_length, 8U,
                                                 HOST_DIAGNOSTIC_STORAGE_READY);
        }
        return ret;
    case HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC:
        return handle_ack(service, request, response);
    case HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC:
        (void)host_protocol_payload_read_u16(request->payload,
                                             request->payload_length, 0U,
                                             &stream_id);
        (void)host_protocol_payload_read_u8(request->payload,
                                            request->payload_length, 2U,
                                            &clear_action);
        switch (clear_action) {
        case HOST_DIAGNOSTIC_CLEAR_TRANSFER:
            if (stream_id == 0U || stream_id != service->active_stream_id ||
                service->stream_state != HOST_DIAGNOSTIC_STREAM_WAITING_ACK) {
                return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
            }
            service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
            service->stream_fragment_sent = 0U;
            finish_stream_announcement(service);
            return set_result(response, HOST_PROTOCOL_RESULT_OK);
        case HOST_DIAGNOSTIC_REQUEST_CLEAR:
        case HOST_DIAGNOSTIC_CONFIRM_CLEAR:
        case HOST_DIAGNOSTIC_CANCEL_CLEAR: {
            if (stream_id != 0U)
                return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
            if (!service->worker)
                return set_result(response, HOST_PROTOCOL_RESULT_STORAGE);
            if (service->persistence_pending)
                return set_result(response, HOST_PROTOCOL_RESULT_BUSY);
            uint32_t expected = 0U;
            if (clear_action == HOST_DIAGNOSTIC_CONFIRM_CLEAR && service->clear_event_sequence_valid)
                expected = service->clear_event_sequence;
            else (void)get_latest_event_sequence(service->diagnostics, &expected);
            enum diagnostics_clear_operation op = clear_action == HOST_DIAGNOSTIC_REQUEST_CLEAR ?
                DIAGNOSTICS_CLEAR_REQUEST : clear_action == HOST_DIAGNOSTIC_CONFIRM_CLEAR ?
                DIAGNOSTICS_CLEAR_CONFIRM : DIAGNOSTICS_CLEAR_CANCEL;
            ++service->persistence_token;
            if (service->persistence_token < UINT32_C(0x80000000)) service->persistence_token = UINT32_C(0x80000000);
            ret = diagnostics_worker_submit_clear(service->worker, op, expected,
                service->persistence_token, service->persistence_generation);
            if (ret != DIAGNOSTICS_OK) return set_result(response,
                ret == DIAGNOSTICS_ERR_QUEUE_FULL || ret == DIAGNOSTICS_ERR_BUSY ?
                    HOST_PROTOCOL_RESULT_BUSY : HOST_PROTOCOL_RESULT_STORAGE);
            service->persistence_action = clear_action;
            service->persistence_expected_event = expected;
            service->persistence_response = *response;
            service->persistence_pending = true;
            *has_response = false;
            return HOST_PROTOCOL_OK;
        }
        default:
            return set_result(response, HOST_PROTOCOL_RESULT_INVALID_PARAMETER);
        }
    default:
        *has_response = false;
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
}
void host_diagnostic_service_cancel_persistence(struct host_diagnostic_service *service)
{
    if (service == NULL) return;
    if (service->worker && service->persistence_pending)
        diagnostics_worker_forget(service->worker, service->persistence_token, service->persistence_generation);
    service->persistence_pending = false;
    service->clear_event_sequence_valid = false;
    service->clear_event_sequence = 0U;
    ++service->persistence_generation;
    if (service->persistence_generation == 0U) service->persistence_generation = 1U;
}
void host_diagnostic_service_bind_worker(struct host_diagnostic_service *service,
                                        struct diagnostics_worker *worker)
{
    if (service == NULL) return;
    host_diagnostic_service_cancel_persistence(service);
    service->worker = worker && worker->diagnostics == service->diagnostics ? worker : NULL;
}
int host_diagnostic_service_poll_persistence(struct host_diagnostic_service *service,
                                            struct host_protocol_frame *response,
                                            bool *has_response)
{
    if (service == NULL || response == NULL || has_response == NULL)
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    *has_response = false;
    if (!service->persistence_pending || !service->worker) return HOST_PROTOCOL_OK;
    struct diagnostics_worker_completion completion;
    int ret = diagnostics_worker_poll_token(service->worker, service->persistence_token,
                                            service->persistence_generation, &completion);
    if (ret == DIAGNOSTICS_ERR_NOT_FOUND) return HOST_PROTOCOL_OK;
    if (ret != DIAGNOSTICS_OK) return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    service->persistence_pending = false;
    *response = service->persistence_response;
    *has_response = true;
    if (completion.status != DIAGNOSTICS_OK)
        return set_result(response, map_diagnostics_result(completion.status));
    uint8_t action = service->persistence_action;
    if (action == HOST_DIAGNOSTIC_REQUEST_CLEAR) {
        service->clear_event_sequence = service->persistence_expected_event;
        service->clear_event_sequence_valid = true;
        return set_result(response, HOST_PROTOCOL_RESULT_CLEAR_PENDING);
    }
    if (action == HOST_DIAGNOSTIC_CONFIRM_CLEAR) {
        uint32_t latest = 0;
        (void)get_latest_event_sequence(service->diagnostics, &latest);
        /* Confirmation owns the REQUEST's event only. A new stream/event is
         * independent and must remain immutable/unconfirmed. */
        if (service->stream_event_sequence == service->persistence_expected_event) {
            service->stream_state = HOST_DIAGNOSTIC_STREAM_ABORTED;
            service->stream_fragment_sent = 0U;
        }
        if (latest == service->persistence_expected_event) {
            service->announcement_pending = false;
            service->announcement_sequence_valid = false;
        } else {
            /* The confirmation targeted an older event; keep the new one visible. */
            service->clear_event_sequence_valid = false;
            return set_result(response, HOST_PROTOCOL_RESULT_BUSY);
        }
    }
    service->clear_event_sequence_valid = false;
    return set_result(response, HOST_PROTOCOL_RESULT_OK);
}
