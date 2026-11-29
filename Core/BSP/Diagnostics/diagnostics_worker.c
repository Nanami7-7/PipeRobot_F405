#include "diagnostics_worker.h"

#include <string.h>

static int valid(const struct diagnostics_worker *w)
{
    return w && w->diagnostics && w->diagnostics->initialized;
}

static void lock(struct diagnostics_worker *w)
{
    if (w->lock) {
        w->lock(w->lock_context);
    }
}

static void unlock(struct diagnostics_worker *w)
{
    if (w->unlock) {
        w->unlock(w->lock_context);
    }
}

static int time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static int retryable_status(int status)
{
    /* diagnostics.c maps erase/write/commit/read/CRC/verify failures to the
     * single STORAGE result. Logical INVALID/BUSY/etc. are terminal. */
    return status == DIAGNOSTICS_ERR_STORAGE;
}

static uint32_t retry_delay_ms(uint8_t retry_count)
{
    uint32_t delay = DIAGNOSTICS_WORKER_RETRY_INITIAL_MS;
    uint8_t shifts = retry_count > 0U ? (uint8_t)(retry_count - 1U) : 0U;

    while (shifts != 0U && delay < DIAGNOSTICS_WORKER_RETRY_MAX_MS) {
        if (delay > DIAGNOSTICS_WORKER_RETRY_MAX_MS / 2U) {
            delay = DIAGNOSTICS_WORKER_RETRY_MAX_MS;
            break;
        }
        delay *= 2U;
        --shifts;
    }
    return delay;
}

void diagnostics_worker_init(struct diagnostics_worker *w, struct diagnostics *d)
{
    if (w) {
        memset(w, 0, sizeof(*w));
        w->diagnostics = d;
    }
}

int diagnostics_worker_bind_lock(struct diagnostics_worker *w,
                                 diagnostics_lock_fn l,
                                 diagnostics_lock_fn u,
                                 void *context)
{
    int ret;

    if (!valid(w) || ((l == NULL) != (u == NULL))) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    ret = diagnostics_bind_lock(w->diagnostics, l, u, context);
    if (ret != DIAGNOSTICS_OK) {
        return ret;
    }
    w->lock = l;
    w->unlock = u;
    w->lock_context = context;
    return DIAGNOSTICS_OK;
}

static int submit(struct diagnostics_worker *w, struct diagnostics_worker_request *r)
{
    if (!valid(w)) {
        return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    }

    lock(w);
    if (w->request_count == DIAGNOSTICS_WORKER_QUEUE_CAPACITY) {
        unlock(w);
        return DIAGNOSTICS_ERR_QUEUE_FULL;
    }

    /* Token+generation uniquely identifies all accepted work, including a
     * request retained for retry after a storage failure. */
    if (w->active_pending &&
        w->active.token == r->token &&
        w->active.generation == r->generation) {
        unlock(w);
        return DIAGNOSTICS_ERR_BUSY;
    }
    for (unsigned i = 0U; i < w->request_count; ++i) {
        const struct diagnostics_worker_request *q =
            &w->requests[(w->request_head + i) % DIAGNOSTICS_WORKER_QUEUE_CAPACITY];
        if (q->token == r->token && q->generation == r->generation) {
            unlock(w);
            return DIAGNOSTICS_ERR_BUSY;
        }
    }
    for (unsigned i = 0U; i < w->completion_count; ++i) {
        if (w->completions[i].token == r->token &&
            w->completions[i].generation == r->generation) {
            unlock(w);
            return DIAGNOSTICS_ERR_BUSY;
        }
    }

    w->requests[(w->request_head + w->request_count) %
                DIAGNOSTICS_WORKER_QUEUE_CAPACITY] = *r;
    ++w->request_count;
    unlock(w);
    return DIAGNOSTICS_OK;
}

int diagnostics_worker_submit_motion(struct diagnostics_worker *w,
                                     const struct diagnostics_motion_command *m,
                                     uint32_t t, uint32_t g)
{
    struct diagnostics_worker_request r = {0};

    if (!m || m->type < 1 || m->type > DIAGNOSTICS_MOTION_SET_VEHICLE || m->axis > 4) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    r.kind = DIAGNOSTICS_WORKER_MOTION;
    r.token = t;
    r.generation = g;
    r.data.motion = *m;
    return submit(w, &r);
}

int diagnostics_worker_submit_event(struct diagnostics_worker *w,
                                    const struct diagnostics_event *e,
                                    uint32_t t, uint32_t g)
{
    struct diagnostics_worker_request r = {0};

    if (!e || e->type < 1 || e->type > 5 ||
        (e->axis > 4 && e->axis != DIAGNOSTICS_AXIS_NONE) ||
        (e->type == DIAGNOSTICS_EVENT_STOP_FAILURE && (!e->axis || e->axis > 4))) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    r.kind = DIAGNOSTICS_WORKER_EVENT;
    r.token = t;
    r.generation = g;
    r.data.event = *e;
    return submit(w, &r);
}

int diagnostics_worker_submit_aux(struct diagnostics_worker *w,
                                  const struct diagnostics_aux_io_state *a,
                                  uint32_t t, uint32_t g)
{
    struct diagnostics_worker_request r = {0};

    if (!a) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    r.kind = DIAGNOSTICS_WORKER_AUX;
    r.token = t;
    r.generation = g;
    r.data.aux = *a;
    return submit(w, &r);
}

int diagnostics_worker_submit_checkpoint(struct diagnostics_worker *w,
                                         uint32_t t, uint32_t g)
{
    struct diagnostics_worker_request r = {0};

    r.kind = DIAGNOSTICS_WORKER_CHECKPOINT;
    r.token = t;
    r.generation = g;
    return submit(w, &r);
}

int diagnostics_worker_submit_clear(struct diagnostics_worker *w,
                                    enum diagnostics_clear_operation op,
                                    uint32_t e, uint32_t t, uint32_t g)
{
    struct diagnostics_worker_request r = {0};

    if (op < DIAGNOSTICS_CLEAR_REQUEST || op > DIAGNOSTICS_CLEAR_CANCEL) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    r.kind = DIAGNOSTICS_WORKER_CLEAR;
    r.token = t;
    r.generation = g;
    r.data.clear.operation = op;
    r.data.clear.expected_event_sequence = e;
    return submit(w, &r);
}

static void complete_locked(struct diagnostics_worker *w,
                            const struct diagnostics_worker_request *r,
                            int status)
{
    w->last_status = status;
    if (status != DIAGNOSTICS_OK) {
        ++w->failure_count;
    }
    if (!w->active.forget) {
        struct diagnostics_worker_completion *c =
            &w->completions[w->completion_count++];
        c->token = r->token;
        c->generation = r->generation;
        c->kind = r->kind;
        c->status = status;
    }
    w->active_pending = 0U;
    w->retry_count = 0U;
    w->retry_after_ms = 0U;
}

int diagnostics_worker_step_at(struct diagnostics_worker *w, uint32_t now_ms)
{
    struct diagnostics_worker_request r;
    int ret;

    if (!valid(w)) {
        return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    }

    lock(w);
    if (w->stepping ||
        (w->completion_count >= DIAGNOSTICS_WORKER_COMPLETION_CAPACITY &&
         !(w->active_pending && w->active.forget))) {
        unlock(w);
        return DIAGNOSTICS_ERR_BUSY;
    }

    if (w->active_pending) {
        if (!time_reached(now_ms, w->retry_after_ms)) {
            unlock(w);
            return DIAGNOSTICS_ERR_BUSY;
        }
        r = w->active;
    } else {
        if (!w->request_count) {
            unlock(w);
            return DIAGNOSTICS_ERR_NOT_FOUND;
        }
        w->active = w->requests[w->request_head];
        w->request_head = (uint8_t)((w->request_head + 1U) %
                                    DIAGNOSTICS_WORKER_QUEUE_CAPACITY);
        --w->request_count;
        w->retry_count = 0U;
        w->retry_after_ms = now_ms;
        w->active_pending = 1U;
        r = w->active;
    }
    w->stepping = 1U;
    unlock(w);

    switch (r.kind) {
    case DIAGNOSTICS_WORKER_MOTION:
        ret = diagnostics_record_motion_command(w->diagnostics, &r.data.motion);
        break;
    case DIAGNOSTICS_WORKER_EVENT:
        ret = diagnostics_record_event(w->diagnostics, &r.data.event);
        break;
    case DIAGNOSTICS_WORKER_AUX:
        ret = diagnostics_update_aux_io(w->diagnostics, &r.data.aux);
        if (ret == DIAGNOSTICS_OK) {
            ret = diagnostics_checkpoint(w->diagnostics);
        }
        break;
    case DIAGNOSTICS_WORKER_CHECKPOINT:
        ret = diagnostics_checkpoint(w->diagnostics);
        break;
    case DIAGNOSTICS_WORKER_CLEAR:
        ret = diagnostics_apply_clear(w->diagnostics,
                                      r.data.clear.operation,
                                      r.data.clear.expected_event_sequence);
        break;
    default:
        ret = DIAGNOSTICS_ERR_INVALID;
        break;
    }

    if (ret == DIAGNOSTICS_ERR_STORAGE) {
        diagnostics_note_storage_error(w->diagnostics);
    }

    lock(w);
    if (retryable_status(ret)) {
        if (w->retry_count != UINT8_MAX) {
            ++w->retry_count;
        }
        w->last_status = ret;
        ++w->failure_count;
        if (w->retry_count >= DIAGNOSTICS_WORKER_MAX_RETRIES) {
            /* Bounded retry: deliver the failure so the next queued request
             * (for example a motion command behind a stuck CLEAR) can run. */
            complete_locked(w, &r, ret);
        } else {
            w->retry_after_ms = now_ms + retry_delay_ms(w->retry_count);
        }
    } else {
        complete_locked(w, &r, ret);
    }
    w->stepping = 0U;
    unlock(w);

    /* Keep the historical step contract: dispatching one request returns OK;
     * the actual operation status is delivered through completion.status. */
    return DIAGNOSTICS_OK;
}

int diagnostics_worker_step(struct diagnostics_worker *w)
{
    uint32_t now_ms = 0U;

    if (!valid(w)) {
        return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    }
    /* Legacy callers have no clock. Run a retained request immediately by
     * using its current deadline; normal timed callers use step_at(). */
    lock(w);
    if (w->active_pending) {
        now_ms = w->retry_after_ms;
    }
    unlock(w);
    return diagnostics_worker_step_at(w, now_ms);
}

int diagnostics_worker_complete_migration(struct diagnostics_worker *w)
{
    int ret;

    if (!valid(w)) {
        return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    }
    lock(w);
    if (w->stepping) {
        unlock(w);
        return DIAGNOSTICS_ERR_BUSY;
    }
    w->stepping = 1U;
    unlock(w);

    /* The transaction gate serializes migration with normal worker I/O. */
    ret = diagnostics_complete_migration(w->diagnostics);
    if (ret == DIAGNOSTICS_ERR_STORAGE) {
        diagnostics_note_storage_error(w->diagnostics);
    }
    lock(w);
    w->last_status = ret;
    if (ret != DIAGNOSTICS_OK) {
        ++w->failure_count;
    }
    w->stepping = 0U;
    unlock(w);
    return ret;
}

static void remove_completion(struct diagnostics_worker *w, unsigned i)
{
    --w->completion_count;
    memmove(&w->completions[i], &w->completions[i + 1U],
            (w->completion_count - i) * sizeof(w->completions[0]));
}

int diagnostics_worker_poll_completion(struct diagnostics_worker *w,
                                       struct diagnostics_worker_completion *c)
{
    if (!valid(w) || !c) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    lock(w);
    if (!w->completion_count) {
        unlock(w);
        return DIAGNOSTICS_ERR_NOT_FOUND;
    }
    *c = w->completions[0];
    remove_completion(w, 0U);
    unlock(w);
    return DIAGNOSTICS_OK;
}

int diagnostics_worker_poll_token(struct diagnostics_worker *w,
                                  uint32_t t, uint32_t g,
                                  struct diagnostics_worker_completion *c)
{
    if (!valid(w) || !c) {
        return DIAGNOSTICS_ERR_INVALID;
    }
    lock(w);
    for (unsigned i = 0U; i < w->completion_count; ++i) {
        if (w->completions[i].token == t &&
            w->completions[i].generation == g) {
            *c = w->completions[i];
            remove_completion(w, i);
            unlock(w);
            return DIAGNOSTICS_OK;
        }
    }
    unlock(w);
    return DIAGNOSTICS_ERR_NOT_FOUND;
}

void diagnostics_worker_forget(struct diagnostics_worker *w,
                               uint32_t t, uint32_t g)
{
    if (!valid(w)) {
        return;
    }
    lock(w);
    for (unsigned i = w->completion_count; i > 0U; --i) {
        if (w->completions[i - 1U].token == t &&
            w->completions[i - 1U].generation == g) {
            remove_completion(w, i - 1U);
        }
    }
    for (unsigned i = 0U; i < w->request_count; ++i) {
        struct diagnostics_worker_request *r =
            &w->requests[(w->request_head + i) % DIAGNOSTICS_WORKER_QUEUE_CAPACITY];
        if (r->token == t && r->generation == g) {
            r->forget = 1U;
        }
    }
    /* A retrying request is still durable work. Only suppress its eventual
     * completion notification; never clear active_pending. */
    if (w->active_pending &&
        w->active.token == t && w->active.generation == g) {
        w->active.forget = 1U;
    }
    unlock(w);
}
