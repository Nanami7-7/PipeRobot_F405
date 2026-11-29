#ifndef DIAGNOSTICS_WORKER_H
#define DIAGNOSTICS_WORKER_H
#include "diagnostics.h"
#ifdef __cplusplus
extern "C" {
#endif
#define DIAGNOSTICS_WORKER_QUEUE_CAPACITY 8U
#define DIAGNOSTICS_WORKER_COMPLETION_CAPACITY 8U
#define DIAGNOSTICS_WORKER_RETRY_INITIAL_MS 100U
#define DIAGNOSTICS_WORKER_RETRY_MAX_MS 5000U
/* Retryable storage failures use backoff but never retry forever: after this
 * many consecutive failures the request completes with the last error, so one
 * bad record cannot block the FIFO (motion commands behind it) indefinitely. */
#define DIAGNOSTICS_WORKER_MAX_RETRIES 3U
enum diagnostics_worker_kind {
    DIAGNOSTICS_WORKER_MOTION = 1, DIAGNOSTICS_WORKER_EVENT,
    DIAGNOSTICS_WORKER_AUX, DIAGNOSTICS_WORKER_CHECKPOINT, DIAGNOSTICS_WORKER_CLEAR
};
struct diagnostics_worker_completion {
    uint32_t token, generation;
    int status;
    enum diagnostics_worker_kind kind;
};
struct diagnostics_worker_request {
    uint32_t token, generation;
    enum diagnostics_worker_kind kind;
    uint8_t forget;
    union {
        struct diagnostics_motion_command motion;
        struct diagnostics_event event;
        struct diagnostics_aux_io_state aux;
        struct { enum diagnostics_clear_operation operation; uint32_t expected_event_sequence; } clear;
    } data;
};
struct diagnostics_worker {
    struct diagnostics *diagnostics;
    diagnostics_lock_fn lock, unlock;
    void *lock_context;
    struct diagnostics_worker_request requests[DIAGNOSTICS_WORKER_QUEUE_CAPACITY];
    struct diagnostics_worker_completion completions[DIAGNOSTICS_WORKER_COMPLETION_CAPACITY];
    struct diagnostics_worker_request active;
    uint8_t request_head, request_count, completion_count, stepping;
    uint8_t active_pending;
    uint8_t retry_count;
    uint32_t retry_after_ms;
    /* StorageTask-owned status remains observable even for forgotten jobs. */
    uint32_t failure_count;
    int last_status;
};
void diagnostics_worker_init(struct diagnostics_worker *, struct diagnostics *);
int diagnostics_worker_bind_lock(struct diagnostics_worker *, diagnostics_lock_fn,
                                 diagnostics_lock_fn, void *context);
int diagnostics_worker_submit_motion(struct diagnostics_worker *,
    const struct diagnostics_motion_command *, uint32_t token, uint32_t generation);
int diagnostics_worker_submit_event(struct diagnostics_worker *,
    const struct diagnostics_event *, uint32_t token, uint32_t generation);
int diagnostics_worker_submit_aux(struct diagnostics_worker *,
    const struct diagnostics_aux_io_state *, uint32_t token, uint32_t generation);
int diagnostics_worker_submit_checkpoint(struct diagnostics_worker *, uint32_t token, uint32_t generation);
int diagnostics_worker_submit_clear(struct diagnostics_worker *, enum diagnostics_clear_operation,
    uint32_t expected_event_sequence, uint32_t token, uint32_t generation);
/* One bounded request/transaction per step, StorageTask only. A retryable
 * storage failure is retried with backoff up to DIAGNOSTICS_WORKER_MAX_RETRIES
 * attempts and then completes with that error instead of blocking the queue.
 * NOT_FOUND=no ready job; BUSY=backpressure or retry delay not elapsed. */
int diagnostics_worker_step(struct diagnostics_worker *);
/* Time-aware variant for StorageTask scheduling. The deadline comparison is
 * unsigned-wrap safe for normal embedded tick intervals. */
int diagnostics_worker_step_at(struct diagnostics_worker *, uint32_t now_ms);
/* Complete deferred legacy migration. This is the only production entry
 * point that may perform the migration write after startup. It shares the
 * worker transaction gate and returns BUSY while another step is in flight. */
int diagnostics_worker_complete_migration(struct diagnostics_worker *);
/* NOT_FOUND means no completion. Poll preserves every unreturned completion. */
int diagnostics_worker_poll_completion(struct diagnostics_worker *, struct diagnostics_worker_completion *);
/* Selective polling: CLEAR and Main must not steal each other's completions. */
int diagnostics_worker_poll_token(struct diagnostics_worker *, uint32_t token, uint32_t generation,
                                  struct diagnostics_worker_completion *);
/* Forget acknowledgements, not durable work already accepted or retrying. */
void diagnostics_worker_forget(struct diagnostics_worker *, uint32_t token, uint32_t generation);
#ifdef __cplusplus
}
#endif
#endif
