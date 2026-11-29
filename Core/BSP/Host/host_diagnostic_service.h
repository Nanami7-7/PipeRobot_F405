#ifndef HOST_DIAGNOSTIC_SERVICE_H
#define HOST_DIAGNOSTIC_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "diagnostics.h"
#include "diagnostics_worker.h"
#include "host_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 0x83 carries a stable diagnostic snapshot in one or more frames.  The
 * protocol header consumes ten bytes, leaving 54 bytes per fragment with the
 * current 64-byte host payload limit.
 */
#define HOST_DIAGNOSTIC_STREAM_DATA_CAPACITY 512U
#define HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX \
    HOST_PROTOCOL_DIAGNOSTIC_FRAGMENT_DATA_MAX
#define HOST_DIAGNOSTIC_STREAM_MAX_FRAGMENTS \
    ((HOST_DIAGNOSTIC_STREAM_DATA_CAPACITY + \
      HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX - 1U) / \
     HOST_DIAGNOSTIC_FRAGMENT_DATA_MAX)
#define HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS 1000U
#define HOST_DIAGNOSTIC_STREAM_MAX_RETRIES 3U

/* GET_REBOOT_DIAGNOSTIC and 0x83 values defined by the V1 host contract. */
#define HOST_DIAGNOSTIC_VERSION             HOST_PROTOCOL_DIAGNOSTIC_VERSION
#define HOST_DIAGNOSTIC_FLAG_FIRST          HOST_PROTOCOL_DIAGNOSTIC_FLAG_FIRST
#define HOST_DIAGNOSTIC_FLAG_LAST           HOST_PROTOCOL_DIAGNOSTIC_FLAG_LAST
#define HOST_DIAGNOSTIC_FLAG_FROM_STORAGE  HOST_PROTOCOL_DIAGNOSTIC_FLAG_FROM_STORAGE
#define HOST_DIAGNOSTIC_STORAGE_EMPTY       0x02U
#define HOST_DIAGNOSTIC_RECORD_KIND_EVENT   HOST_PROTOCOL_DIAGNOSTIC_RECORD_KIND_EVENT
#define HOST_DIAGNOSTIC_SCOPE_LATEST_UNCONFIRMED 0x00U

/*
 * V1 keeps the legacy diagnostic body layout at offset zero.  The integrity
 * envelope is therefore appended to the raw blob so old decoders can still
 * parse the body they know, while new decoders can validate the complete
 * reassembled stream.
 */
#define HOST_DIAGNOSTIC_BLOB_MAGIC                    UINT32_C(0x44494147)
#define HOST_DIAGNOSTIC_BLOB_SCHEMA_VERSION           UINT16_C(2)
#define HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH           12U
#define HOST_DIAGNOSTIC_BLOB_TRAILER_MAGIC_OFFSET     0U
#define HOST_DIAGNOSTIC_BLOB_TRAILER_SCHEMA_OFFSET    4U
#define HOST_DIAGNOSTIC_BLOB_TRAILER_LENGTH_OFFSET    6U
#define HOST_DIAGNOSTIC_BLOB_TRAILER_CRC32_OFFSET     8U

/* Values used in the 0x83 ACK request payload. */
enum host_diagnostic_ack_kind {
    HOST_DIAGNOSTIC_ACK_NEXT = 0x00,
    HOST_DIAGNOSTIC_ACK_NACK = 0x01,
    HOST_DIAGNOSTIC_ACK_COMPLETE = 0x02,
    HOST_DIAGNOSTIC_ACK_ABORT = 0x03
};

enum host_diagnostic_stream_state {
    HOST_DIAGNOSTIC_STREAM_IDLE = 0,
    HOST_DIAGNOSTIC_STREAM_WAITING_ACK = 1,
    HOST_DIAGNOSTIC_STREAM_COMPLETE = 2,
    HOST_DIAGNOSTIC_STREAM_ABORTED = 3
};

/*
 * Protocol adapter for the reboot/host-disconnect diagnostic record.  The
 * storage model stays independent from transport; this adapter owns only a
 * bounded, immutable snapshot while a 0x83 stream is in progress.
 *
 * The diagnostic stream is deliberately separate from ordinary responses:
 * handle() emits only the small response to a request, while callers obtain
 * TYPE_DIAGNOSTIC frames through build_current_frame()/poll().  This lets the
 * host service schedule the stream as a low-priority unsolicited TX without
 * consuming its ordinary response reservation.
 */
struct host_diagnostic_service {
    struct diagnostics *diagnostics;
    struct diagnostics_worker *worker;
    bool persistence_pending;
    uint8_t persistence_action;
    uint32_t persistence_token, persistence_generation;
    uint32_t persistence_expected_event;
    struct host_protocol_frame persistence_response;
    bool heartbeat_seen;
    bool announcement_pending;
    uint16_t next_stream_id;
    uint16_t active_stream_id;

    uint8_t stream_state;
    uint8_t stream_fragment_sent;
    uint8_t stream_retry_count;
    uint8_t stream_reserved;
    uint16_t stream_fragment_index;
    uint16_t stream_total_fragments;
    uint16_t stream_data_length;
    uint16_t stream_reserved2;
    uint32_t stream_last_tx_ms;
    uint32_t stream_crc32;
    uint32_t stream_event_sequence;
    uint32_t announcement_event_sequence;
    uint32_t clear_event_sequence;
    bool announcement_sequence_valid;
    bool clear_event_sequence_valid;
    uint8_t stream_data[HOST_DIAGNOSTIC_STREAM_DATA_CAPACITY];
};

void host_diagnostic_service_init(struct host_diagnostic_service *service,
                                  struct diagnostics *diagnostics);
/* Runtime owns worker. CLEAR responses are deferred until durable completion. */
void host_diagnostic_service_bind_worker(struct host_diagnostic_service *, struct diagnostics_worker *);
int host_diagnostic_service_poll_persistence(struct host_diagnostic_service *,
    struct host_protocol_frame *response, bool *has_response);
void host_diagnostic_service_cancel_persistence(struct host_diagnostic_service *);

void host_diagnostic_service_note_valid_heartbeat(
    struct host_diagnostic_service *service);
bool host_diagnostic_service_has_announcement(
    const struct host_diagnostic_service *service);
void host_diagnostic_service_mark_announcement_sent(
    struct host_diagnostic_service *service);

/* Build the first unsolicited TYPE_DIAGNOSTIC frame after first heartbeat. */
int host_diagnostic_service_build_announcement(
    struct host_diagnostic_service *service,
    uint16_t sequence,
    uint32_t now_ms,
    struct host_protocol_frame *frame);

/* Build the currently pending fragment and arm its timeout at now_ms. */
int host_diagnostic_service_build_current_frame(
    struct host_diagnostic_service *service,
    uint16_t sequence,
    uint32_t now_ms,
    struct host_protocol_frame *frame);

/*
 * Emit an unsent current fragment immediately, or retransmit it after
 * HOST_DIAGNOSTIC_STREAM_TIMEOUT_MS. has_frame is false when no stream is
 * pending or the timeout has not elapsed. After
 * HOST_DIAGNOSTIC_STREAM_MAX_RETRIES retransmissions, the stream is aborted
 * and HOST_PROTOCOL_RESULT_TIMEOUT is returned.
 */
int host_diagnostic_service_poll(
    struct host_diagnostic_service *service,
    uint32_t now_ms,
    uint16_t sequence,
    struct host_protocol_frame *frame,
    bool *has_frame);

bool host_diagnostic_service_stream_active(
    const struct host_diagnostic_service *service);
enum host_diagnostic_stream_state host_diagnostic_service_stream_state(
    const struct host_diagnostic_service *service);
uint16_t host_diagnostic_service_stream_id(
    const struct host_diagnostic_service *service);
uint16_t host_diagnostic_service_current_fragment(
    const struct host_diagnostic_service *service);
uint16_t host_diagnostic_service_total_fragments(
    const struct host_diagnostic_service *service);
uint32_t host_diagnostic_service_stream_crc32(
    const struct host_diagnostic_service *service);

bool host_diagnostic_service_is_command(uint8_t command);
int host_diagnostic_service_handle(
    struct host_diagnostic_service *service,
    const struct host_protocol_frame *request,
    struct host_protocol_frame *response,
    bool *has_response,
    uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* HOST_DIAGNOSTIC_SERVICE_H */
