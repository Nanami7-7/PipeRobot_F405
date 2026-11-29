/** Portable diagnostic journal. Direct persistence entry points run only on
 * StorageTask (or single-threaded startup/tests); snapshot setters never do I/O. */
#include "diagnostics.h"
#include "../Motor/dc_motor.h"
#include <stdbool.h>
#include <string.h>

/* Temporary bring-up observability (read over SWD). */
volatile int32_t g_dbg_persist_erase = -99;
volatile int32_t g_dbg_persist_write = -99;
volatile int32_t g_dbg_persist_commit = -99;
volatile int32_t g_dbg_persist_read = -99;
volatile int32_t g_dbg_persist_cmp = -99;
volatile int32_t g_dbg_persist_decode = -99;
volatile uint32_t g_dbg_persist_slot = 0;
volatile uint32_t g_dbg_persist_diff_off = 0xFFFFFFFFU;
volatile uint8_t g_dbg_persist_diff_w = 0U;
volatile uint8_t g_dbg_persist_diff_r = 0U;

static void ram_lock(const struct diagnostics *d) { if (d->lock) d->lock(d->lock_context); }
static void ram_unlock(const struct diagnostics *d) { if (d->unlock) d->unlock(d->lock_context); }
static int ready(const struct diagnostics *d) { return d && d->initialized; }
int diagnostics_bind_lock(struct diagnostics *d, diagnostics_lock_fn lock,
                          diagnostics_lock_fn unlock, void *context)
{
    if (!ready(d) || ((lock == NULL) != (unlock == NULL))) return DIAGNOSTICS_ERR_INVALID;
    d->lock = lock; d->unlock = unlock; d->lock_context = context;
    return DIAGNOSTICS_OK;
}
uint32_t diagnostics_crc32(const void *data, size_t length)
{
    const uint8_t *p = data;
    uint32_t crc = UINT32_MAX;
    if (!p && length) return 0;
    for (size_t i = 0; i < length; ++i) {
        crc ^= p[i];
        for (unsigned b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ ((crc & 1) ? UINT32_C(0xedb88320) : 0);
    }
    return ~crc;
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static uint64_t get64(const uint8_t *p) { return get32(p) | ((uint64_t)get32(p+4)<<32); }
static void put16(uint8_t *p, uint16_t x) { p[0]=(uint8_t)x; p[1]=(uint8_t)(x>>8); }
static void put32(uint8_t *p, uint32_t x) { for (unsigned i=0;i<4;++i) p[i]=(uint8_t)(x>>(8*i)); }
static void put64(uint8_t *p, uint64_t x) { put32(p,(uint32_t)x); put32(p+4,(uint32_t)(x>>32)); }
static size_t age_index(uint8_t head, size_t cap, size_t age)
{ return ((size_t)head + cap - 1 - age) % cap; }
static uint32_t latest_event(const struct diagnostics_state *s)
{ return s->event_history_count ? s->event_history[age_index(s->event_history_head,8,0)].sequence : 0; }
static bool state_valid(const struct diagnostics_state *s)
{
    if (!s->sequence || s->motion_history_count>2 || s->motion_history_head>=2 ||
        s->event_history_count>8 || s->event_history_head>=8 ||
        s->clear_requested>1 || s->clear_unconfirmed>1 || s->clear_confirmed>1 ||
        (s->dc.valid_fields & ~UINT32_C(15)) || (s->dc.state_flags & ~UINT32_C(31))) return false;
    for (size_t i=0;i<3;++i) if (s->axes[i].valid_fields & ~UINT32_C(31)) return false;
    return true;
}
static void encode_axis(uint8_t *p, const struct diagnostics_axis_status *s)
{
    put32(p,s->valid_fields); put32(p+4,s->state_flags); put32(p+8,s->alarm_code);
    put64(p+12,(uint64_t)s->position); put32(p+20,(uint32_t)s->velocity);
    put32(p+24,(uint32_t)s->current); put32(p+28,(uint32_t)s->temperature);
}
static void decode_axis(const uint8_t *p, struct diagnostics_axis_status *s, bool legacy)
{
    s->valid_fields=get32(p); s->state_flags=get32(p+4); s->alarm_code=get32(p+8);
    unsigned off=legacy?16:12;
    s->position=(int64_t)get64(p+off); s->velocity=(int32_t)get32(p+off+8);
    s->current=(int32_t)get32(p+off+12); s->temperature=(int32_t)get32(p+off+16);
}
static void encode_motion(uint8_t *p, const struct diagnostics_motion_command *s)
{
    put32(p,s->sequence); put32(p+4,s->timestamp_ms); p[8]=s->axis; p[9]=s->type;
    put16(p+10,0); put64(p+12,(uint64_t)s->position); put32(p+20,(uint32_t)s->velocity);
    put32(p+24,s->acceleration); put32(p+28,s->deceleration); put32(p+32,(uint32_t)s->result);
}
static void decode_motion(const uint8_t *p, struct diagnostics_motion_command *s, bool legacy)
{
    s->sequence=legacy?DIAGNOSTICS_HOST_SEQUENCE_UNKNOWN:get32(p);
    s->timestamp_ms=get32(p+4); s->axis=p[8]; s->type=p[9]; s->reserved=0;
    unsigned off=legacy?16:12;
    s->position=(int64_t)get64(p+off); s->velocity=(int32_t)get32(p+off+8);
    s->acceleration=get32(p+off+12); s->deceleration=get32(p+off+16);
    s->result=(int32_t)get32(p+off+20);
}
static void encode_event(uint8_t *p, const struct diagnostics_event *s)
{
    put32(p,s->sequence); put32(p+4,s->timestamp_ms); p[8]=s->type;
    p[9]=s->axis==DIAGNOSTICS_AXIS_NONE?0:s->axis; put16(p+10,0);
    put32(p+12,s->code); put32(p+16,(uint32_t)s->detail);
}
static void decode_event(const uint8_t *p, struct diagnostics_event *s)
{
    s->sequence=get32(p); s->timestamp_ms=get32(p+4); s->type=p[8];
    s->axis=p[9]==DIAGNOSTICS_AXIS_NONE?0:p[9]; s->reserved=0;
    s->code=get32(p+12); s->detail=(int32_t)get32(p+16);
}
static void encode_record(struct diagnostics_storage_record *r, const struct diagnostics_state *s)
{
    uint8_t *p=r->bytes+20;
    memset(r,0,sizeof(*r));
    put32(p,s->sequence);
    for (unsigned i=0;i<3;++i) encode_axis(p+4+32*i,&s->axes[i]);
    put32(p+100,s->dc.valid_fields); put32(p+104,s->dc.state_flags);
    put32(p+108,s->dc.target_rpm); put32(p+112,s->dc.voltage_mV);
    put32(p+116,s->dc.fault_code); put32(p+120,s->dc.snapshot_age_ms);
    put32(p+124,s->aux_io.input_bits); put32(p+128,s->aux_io.output_bits); put32(p+132,s->aux_io.fault_bits);
    for (unsigned i=0;i<2;++i) encode_motion(p+136+36*i,&s->motion_history[i]);
    p[208]=s->motion_history_count; p[209]=s->motion_history_head;
    p[210]=s->event_history_count; p[211]=s->event_history_head;
    for (unsigned i=0;i<8;++i) encode_event(p+212+20*i,&s->event_history[i]);
    p[372]=s->clear_requested; p[373]=s->clear_unconfirmed; p[374]=s->clear_confirmed;
    p[375]=s->reserved & DIAGNOSTICS_STORAGE_ERROR_LATCH;
    put32(r->bytes,DIAGNOSTICS_RECORD_MAGIC); put16(r->bytes+4,DIAGNOSTICS_RECORD_VERSION);
    put16(r->bytes+6,DIAGNOSTICS_STORAGE_PAYLOAD_SIZE); put32(r->bytes+8,s->sequence);
    put32(r->bytes+12,diagnostics_crc32(p,DIAGNOSTICS_STORAGE_PAYLOAD_SIZE)); r->bytes[16]=0xff;
}
int diagnostics_decode_record(const struct diagnostics_storage_record *r, struct diagnostics_state *s)
{
    if (!r || !s) return DIAGNOSTICS_ERR_INVALID;
    const uint8_t *p=r->bytes+20;
    if (get32(r->bytes)!=DIAGNOSTICS_RECORD_MAGIC || get16(r->bytes+4)!=DIAGNOSTICS_RECORD_VERSION ||
        get16(r->bytes+6)!=DIAGNOSTICS_STORAGE_PAYLOAD_SIZE || r->bytes[16]!=DIAGNOSTICS_RECORD_COMMIT_VALUE ||
        get32(r->bytes+8)!=get32(p) || get32(r->bytes+12)!=diagnostics_crc32(p,DIAGNOSTICS_STORAGE_PAYLOAD_SIZE))
        return DIAGNOSTICS_ERR_INVALID;
    memset(s,0,sizeof(*s)); s->sequence=get32(p);
    for (unsigned i=0;i<3;++i) decode_axis(p+4+32*i,&s->axes[i],false);
    s->dc.valid_fields=get32(p+100); s->dc.state_flags=get32(p+104); s->dc.target_rpm=get32(p+108);
    s->dc.voltage_mV=get32(p+112); s->dc.fault_code=get32(p+116); s->dc.snapshot_age_ms=get32(p+120);
    s->aux_io.input_bits=get32(p+124); s->aux_io.output_bits=get32(p+128); s->aux_io.fault_bits=get32(p+132);
    for (unsigned i=0;i<2;++i) decode_motion(p+136+36*i,&s->motion_history[i],false);
    s->motion_history_count=p[208]; s->motion_history_head=p[209];
    s->event_history_count=p[210]; s->event_history_head=p[211];
    for (unsigned i=0;i<8;++i) decode_event(p+212+20*i,&s->event_history[i]);
    s->clear_requested=p[372]; s->clear_unconfirmed=p[373]; s->clear_confirmed=p[374];
    s->reserved=p[375] & DIAGNOSTICS_STORAGE_ERROR_LATCH;
    if(s->reserved) s->aux_io.fault_bits |= DIAGNOSTICS_AUX_FAULT_STORAGE;
    return state_valid(s)?DIAGNOSTICS_OK:DIAGNOSTICS_ERR_INVALID;
}
int diagnostics_decode_legacy(const uint8_t r[DIAGNOSTICS_LEGACY_SLOT_SIZE], struct diagnostics_state *s)
{
    if (!r || !s) return DIAGNOSTICS_ERR_INVALID;
    const uint8_t *p=r+DIAGNOSTICS_LEGACY_STATE_OFFSET;
    if (get32(r)!=DIAGNOSTICS_RECORD_MAGIC || get16(r+4)!=1 || get16(r+6)!=DIAGNOSTICS_LEGACY_STATE_SIZE ||
        r[16]!=DIAGNOSTICS_RECORD_COMMIT_VALUE || get32(r+8)!=get32(p) ||
        get32(r+12)!=diagnostics_crc32(p,DIAGNOSTICS_LEGACY_STATE_SIZE)) return DIAGNOSTICS_ERR_INVALID;
    memset(s,0,sizeof(*s)); s->sequence=get32(p);
    for (unsigned i=0;i<3;++i) decode_axis(p+8+40*i,&s->axes[i],true);
    /* No recoverable DC feedback or host motion sequence exists in V1. */
    s->aux_io.input_bits=get32(p+128); s->aux_io.output_bits=get32(p+132); s->aux_io.fault_bits=get32(p+136);
    for (unsigned i=0;i<2;++i) decode_motion(p+144+40*i,&s->motion_history[i],true);
    s->motion_history_count=p[224]; s->motion_history_head=p[225];
    s->event_history_count=p[226]; s->event_history_head=p[227];
    for (unsigned i=0;i<8;++i) decode_event(p+228+20*i,&s->event_history[i]);
    s->clear_requested=p[388]; s->clear_unconfirmed=p[389]; s->clear_confirmed=p[390];
    return state_valid(s)?DIAGNOSTICS_OK:DIAGNOSTICS_ERR_INVALID;
}
static bool blank(const uint8_t *p,size_t n) { for(size_t i=0;i<n;++i) if(p[i]!=0xff) return false; return true; }
static bool newer(uint32_t a,uint32_t b) { return (int32_t)(a-b)>0; }
static int begin_candidate(struct diagnostics *d, struct diagnostics_state *s)
{
    if (!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    ram_lock(d);
    if (d->persistence_busy) { ram_unlock(d); return DIAGNOSTICS_ERR_BUSY; }
    d->persistence_busy=1; *s=d->state; s->sequence=d->next_sequence;
    ram_unlock(d); return DIAGNOSTICS_OK;
}
static int persist(struct diagnostics *d, const struct diagnostics_state *s)
{
    struct diagnostics_storage_record r, readback;
    struct diagnostics_state decoded;
    uint32_t address=d->next_slot*DIAGNOSTICS_STORAGE_SLOT_SIZE;
    uint8_t commit=DIAGNOSTICS_RECORD_COMMIT_VALUE;
    int ret=DIAGNOSTICS_ERR_STORAGE;
    int erase_ret, write_ret, commit_ret, read_ret, cmp_ret=-99, decode_ret=-99;
    encode_record(&r,s);
    g_dbg_persist_slot=d->next_slot;
    erase_ret=d->storage.ops->erase(d->storage.context,address,sizeof(r));
    write_ret=(erase_ret==0)?d->storage.ops->write(d->storage.context,address,&r,sizeof(r)):-99;
    commit_ret=(write_ret==0)?d->storage.ops->write(d->storage.context,address+DIAGNOSTICS_RECORD_COMMIT_OFFSET,&commit,1):-99;
    read_ret=(commit_ret==0)?d->storage.ops->read(d->storage.context,address,&readback,sizeof(readback)):-99;
    if(read_ret==0) {
        r.bytes[16]=commit;
        cmp_ret=memcmp(&r,&readback,sizeof(r));
        if(cmp_ret==0) {
            decode_ret=diagnostics_decode_record(&readback,&decoded);
            if(decode_ret==DIAGNOSTICS_OK) ret=DIAGNOSTICS_OK;
        } else {
            g_dbg_persist_diff_off=0xFFFFFFFFU;
            for(size_t di=0U; di<sizeof(r); ++di) {
                if(r.bytes[di]!=readback.bytes[di]) {
                    g_dbg_persist_diff_off=(uint32_t)di;
                    g_dbg_persist_diff_w=r.bytes[di];
                    g_dbg_persist_diff_r=readback.bytes[di];
                    break;
                }
            }
        }
    }
    g_dbg_persist_erase=erase_ret; g_dbg_persist_write=write_ret;
    g_dbg_persist_commit=commit_ret; g_dbg_persist_read=read_ret;
    g_dbg_persist_cmp=cmp_ret; g_dbg_persist_decode=decode_ret;
    ram_lock(d);
    if (ret==DIAGNOSTICS_OK) {
        /* Snapshot producers may have run during I/O. Do not roll their RAM back. */
        struct diagnostics_state current=d->state;
        d->state=*s; memcpy(d->state.axes,current.axes,sizeof(current.axes));
        d->state.dc=current.dc; d->state.aux_io=current.aux_io;
        d->state.reserved |= current.reserved & DIAGNOSTICS_STORAGE_ERROR_LATCH;
        d->next_slot=(d->next_slot+1)%DIAGNOSTICS_STORAGE_SLOT_COUNT;
        d->next_sequence=s->sequence+1; if(!d->next_sequence) d->next_sequence=1;
    }
    if(ret!=DIAGNOSTICS_OK) {
        d->state.reserved |= DIAGNOSTICS_STORAGE_ERROR_LATCH;
        d->state.aux_io.fault_bits |= DIAGNOSTICS_AUX_FAULT_STORAGE;
    }
    d->persistence_busy=0; ram_unlock(d); return ret;
}
int diagnostics_checkpoint(struct diagnostics *d)
{ struct diagnostics_state s; int ret=begin_candidate(d,&s); return ret?ret:persist(d,&s); }
static int diagnostics_init_impl(struct diagnostics *d,
                                 const struct diagnostics_storage *storage,
                                 int defer_writes)
{
    if(!d || !storage || !storage->ops || !storage->ops->read || !storage->ops->write ||
       !storage->ops->erase || storage->capacity<DIAGNOSTICS_STORAGE_REQUIRED_SIZE) return DIAGNOSTICS_ERR_INVALID;
    memset(d,0,sizeof(*d)); d->storage=*storage;
    d->defer_writes = defer_writes ? 1U : 0U;
    bool found=false; uint32_t latest_slot=0;
    for(uint32_t slot=0;slot<DIAGNOSTICS_STORAGE_SLOT_COUNT;++slot) {
        struct diagnostics_storage_record r; struct diagnostics_state s;
        if(storage->ops->read(storage->context,slot*DIAGNOSTICS_STORAGE_SLOT_SIZE,&r,sizeof(r))) return DIAGNOSTICS_ERR_STORAGE;
        if(blank(r.bytes,sizeof(r))) continue;
        if(diagnostics_decode_record(&r,&s)!=0) { ++d->invalid_record_count; continue; }
        if(!found || newer(s.sequence,d->state.sequence)) { d->state=s; latest_slot=slot; found=true; }
    }
    if(found) d->next_slot=(latest_slot+1)%DIAGNOSTICS_STORAGE_SLOT_COUNT;
    bool migrate=false;
    if(!found && storage->ops->read_legacy) {
        for(uint32_t slot=0;slot<DIAGNOSTICS_STORAGE_SLOT_COUNT;++slot) {
            uint8_t r[DIAGNOSTICS_LEGACY_SLOT_SIZE]; struct diagnostics_state s;
            if(storage->ops->read_legacy(storage->context,slot,r,sizeof(r))) return DIAGNOSTICS_ERR_STORAGE;
            if(blank(r,sizeof(r))) continue;
            if(diagnostics_decode_legacy(r,&s)!=0) { ++d->invalid_record_count; continue; }
            if(!migrate || newer(s.sequence,d->state.sequence)) { d->state=s; migrate=true; }
        }
    }
    d->next_sequence=d->state.sequence+1; if(!d->next_sequence) d->next_sequence=1;
    d->initialized=1;
    /* Migration writes exactly one new-bank record. A failure retains legacy RAM
     * and every byte of the read-only old bank; retry at next startup. */
    if(migrate) {
        if(d->defer_writes) {
            /* 审核修正：调用方处于不可写上下文（如 osKernelStart() 之前），
             * 此处只登记待迁移，由 diagnostics_complete_migration() 在安全上下文完成。
             * 这样"启动前只读"的设计约束得以保持（见 B0/C9）。 */
            d->migration_pending=1U;
            return DIAGNOSTICS_OK;
        }
        return diagnostics_checkpoint(d);
    }
    return DIAGNOSTICS_OK;
}

int diagnostics_init(struct diagnostics *d,const struct diagnostics_storage *storage)
{
    return diagnostics_init_impl(d, storage, 0);
}

int diagnostics_init_deferred(struct diagnostics *d,
                              const struct diagnostics_storage *storage)
{
    return diagnostics_init_impl(d, storage, 1);
}

void diagnostics_set_defer_writes(struct diagnostics *d,int defer)
{
    if(d!=NULL) d->defer_writes = defer ? 1U : 0U;
}

int diagnostics_complete_migration(struct diagnostics *d)
{
    if(d==NULL || !d->initialized) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!d->migration_pending) return DIAGNOSTICS_OK;   /* 无待处理项 */
    d->defer_writes = 0U;
    int ret=diagnostics_checkpoint(d);
    if(ret==DIAGNOSTICS_OK) d->migration_pending=0U;
    return ret;
}

int diagnostics_get_state(const struct diagnostics *d,struct diagnostics_state *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d); *s=d->state; ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_get_state_at(const struct diagnostics *d,uint32_t now_ms,
                             struct diagnostics_state *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d);
    *s=d->state;
    if(d->dc_snapshot_valid) s->dc.snapshot_age_ms=now_ms-d->dc_snapshot_ms;
    ram_unlock(d);
    return DIAGNOSTICS_OK;
}
int diagnostics_get_axis_status(const struct diagnostics *d,uint8_t axis,struct diagnostics_axis_status *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    if(!axis || axis>3) return DIAGNOSTICS_ERR_RANGE;
    ram_lock(d); *s=d->state.axes[axis-1]; ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_get_aux_io(const struct diagnostics *d,struct diagnostics_aux_io_state *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d); *s=d->state.aux_io; ram_unlock(d); return DIAGNOSTICS_OK;
}
uint32_t diagnostics_get_sequence(const struct diagnostics *d)
{ if(!ready(d)) return 0; ram_lock(d); uint32_t n=d->state.sequence; ram_unlock(d); return n; }
size_t diagnostics_get_invalid_record_count(const struct diagnostics *d)
{ return ready(d)?d->invalid_record_count:0; }
int diagnostics_set_snapshot(struct diagnostics *d,const struct diagnostics_axis_status axes[3],
                             const struct diagnostics_aux_io_state *aux)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!axes) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d); memcpy(d->state.axes,axes,sizeof(d->state.axes));
    for(unsigned i=0;i<3;++i) d->state.axes[i].valid_fields &= 31;
    if(aux) d->state.aux_io=*aux;
    if(d->state.reserved & DIAGNOSTICS_STORAGE_ERROR_LATCH) d->state.aux_io.fault_bits |= DIAGNOSTICS_AUX_FAULT_STORAGE;
    ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_update_axis_status(struct diagnostics *d,uint8_t axis,const struct diagnostics_axis_status *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    if(!axis || axis>3) return DIAGNOSTICS_ERR_RANGE;
    ram_lock(d); d->state.axes[axis-1]=*s; d->state.axes[axis-1].valid_fields &= 31;
    ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_update_aux_io(struct diagnostics *d,const struct diagnostics_aux_io_state *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d); d->state.aux_io=*s;
    if(d->state.reserved & DIAGNOSTICS_STORAGE_ERROR_LATCH) d->state.aux_io.fault_bits |= DIAGNOSTICS_AUX_FAULT_STORAGE;
    ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_update_dc_status(struct diagnostics *d,const struct dc_motor_snapshot *s,uint32_t now_ms)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    struct diagnostics_dc_status history={0};
    /* Live bit0 is target, history bit0 is state: never copy the bitmask. */
    if((s->state_valid & DC_MOTOR_STATE_MASK)==DC_MOTOR_STATE_MASK) history.valid_fields |= DIAGNOSTICS_DC_VALID_STATE;
    if(s->valid_fields & DC_MOTOR_VALID_TARGET) history.valid_fields |= DIAGNOSTICS_DC_VALID_TARGET;
    if(s->valid_fields & DC_MOTOR_VALID_VOLTAGE) history.valid_fields |= DIAGNOSTICS_DC_VALID_VOLTAGE;
    if(s->valid_fields & DC_MOTOR_VALID_FAULT) history.valid_fields |= DIAGNOSTICS_DC_VALID_FAULT;
    history.state_flags=(uint32_t)(s->state_flags & s->state_valid & DC_MOTOR_STATE_MASK);
    history.target_rpm=s->target_rpm; history.voltage_mV=s->voltage_mV; history.fault_code=s->fault_code;
    ram_lock(d); d->state.dc=history; d->dc_snapshot_ms=now_ms; d->dc_snapshot_valid=1;
    ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_get_dc_status(const struct diagnostics *d,uint32_t now_ms,struct diagnostics_dc_status *s)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!s) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d); *s=d->state.dc;
    s->snapshot_age_ms=d->dc_snapshot_valid ? now_ms-d->dc_snapshot_ms : UINT32_MAX;
    ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_record_motion_command(struct diagnostics *d,const struct diagnostics_motion_command *cmd)
{
    if(!cmd || cmd->type<1 || cmd->type>13 || cmd->axis>4) return DIAGNOSTICS_ERR_INVALID;
    struct diagnostics_state s; int ret=begin_candidate(d,&s); if(ret) return ret;
    struct diagnostics_motion_command stored=*cmd; stored.reserved=0;
    /* Host sequence is independent from diagnostic checkpoint sequence. */
    /* ACCEPTED and COMPLETED update the same retained request. Timestamp is
     * the original acceptance timestamp, not the completion wall clock. */
    if (stored.sequence != DIAGNOSTICS_HOST_SEQUENCE_UNKNOWN) {
        for (size_t age=0; age<s.motion_history_count; ++age) {
            size_t i=age_index(s.motion_history_head,2,age);
            const struct diagnostics_motion_command *old=&s.motion_history[i];
            if(old->sequence==stored.sequence && old->type==stored.type &&
               old->axis==stored.axis && old->timestamp_ms==stored.timestamp_ms) {
                s.motion_history[i]=stored;
                return persist(d,&s);
            }
        }
    }
    s.motion_history[s.motion_history_head]=stored;
    s.motion_history_head=(uint8_t)((s.motion_history_head+1)%2);
    if(s.motion_history_count<2) ++s.motion_history_count;
    return persist(d,&s);
}
size_t diagnostics_motion_command_count(const struct diagnostics *d)
{ if(!ready(d)) return 0; ram_lock(d); size_t n=d->state.motion_history_count; ram_unlock(d); return n; }
int diagnostics_get_motion_command(const struct diagnostics *d,size_t age,struct diagnostics_motion_command *cmd)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!cmd) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d);
    if(age>=d->state.motion_history_count) { ram_unlock(d); return DIAGNOSTICS_ERR_NOT_FOUND; }
    *cmd=d->state.motion_history[age_index(d->state.motion_history_head,2,age)]; ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_record_event(struct diagnostics *d,const struct diagnostics_event *e)
{
    if(!e || e->type<1 || e->type>5 || (e->axis>4 && e->axis!=DIAGNOSTICS_AXIS_NONE) ||
       (e->type==DIAGNOSTICS_EVENT_STOP_FAILURE && (!e->axis || e->axis>4))) return DIAGNOSTICS_ERR_INVALID;
    struct diagnostics_state s; int ret=begin_candidate(d,&s); if(ret) return ret;
    struct diagnostics_event stored=*e; stored.sequence=s.sequence; stored.reserved=0;
    if(stored.axis==DIAGNOSTICS_AXIS_NONE) stored.axis=0;
    s.event_history[s.event_history_head]=stored; s.event_history_head=(uint8_t)((s.event_history_head+1)%8);
    if(s.event_history_count<8) ++s.event_history_count;
    s.clear_requested=0; s.clear_unconfirmed=1; s.clear_confirmed=0;
    return persist(d,&s);
}
static int simple_event(struct diagnostics *d,uint32_t ms,uint8_t type,uint8_t axis,uint32_t code,int32_t detail)
{ struct diagnostics_event e={0}; e.timestamp_ms=ms; e.type=type; e.axis=axis; e.code=code; e.detail=detail; return diagnostics_record_event(d,&e); }
int diagnostics_record_fault(struct diagnostics *d,uint32_t ms,uint8_t axis,uint32_t code,int32_t detail)
{ return simple_event(d,ms,DIAGNOSTICS_EVENT_FAULT,axis,code,detail); }
int diagnostics_record_reset(struct diagnostics *d,uint32_t ms,uint32_t code,int32_t detail)
{ return simple_event(d,ms,DIAGNOSTICS_EVENT_RESET,0,code,detail); }
int diagnostics_record_iwdg(struct diagnostics *d,uint32_t ms,int32_t detail)
{ return simple_event(d,ms,DIAGNOSTICS_EVENT_IWDG,0,0,detail); }
int diagnostics_record_host_disconnect(struct diagnostics *d,uint32_t ms,int32_t detail)
{ return simple_event(d,ms,DIAGNOSTICS_EVENT_HOST_DISCONNECT,0,0,detail); }
int diagnostics_record_stop_failure(struct diagnostics *d,uint32_t ms,uint8_t axis,uint32_t code,int32_t detail)
{ return simple_event(d,ms,DIAGNOSTICS_EVENT_STOP_FAILURE,axis,code,detail); }
size_t diagnostics_event_count(const struct diagnostics *d)
{ if(!ready(d)) return 0; ram_lock(d); size_t n=d->state.event_history_count; ram_unlock(d); return n; }
int diagnostics_get_event(const struct diagnostics *d,size_t age,struct diagnostics_event *e)
{
    if(!ready(d)) return DIAGNOSTICS_ERR_NOT_INITIALIZED;
    if(!e) return DIAGNOSTICS_ERR_INVALID;
    ram_lock(d);
    if(age>=d->state.event_history_count) { ram_unlock(d); return DIAGNOSTICS_ERR_NOT_FOUND; }
    *e=d->state.event_history[age_index(d->state.event_history_head,8,age)]; ram_unlock(d); return DIAGNOSTICS_OK;
}
int diagnostics_apply_clear(struct diagnostics *d,enum diagnostics_clear_operation op,uint32_t expected)
{
    if(op<DIAGNOSTICS_CLEAR_REQUEST || op>DIAGNOSTICS_CLEAR_CANCEL) return DIAGNOSTICS_ERR_INVALID;
    struct diagnostics_state s; int ret=begin_candidate(d,&s); if(ret) return ret;
    s.clear_requested=op==DIAGNOSTICS_CLEAR_REQUEST;
    if(op==DIAGNOSTICS_CLEAR_REQUEST) { s.clear_unconfirmed=1; s.clear_confirmed=0; }
    else if(op==DIAGNOSTICS_CLEAR_CONFIRM) {
        bool matches=latest_event(&s)==expected;
        s.clear_unconfirmed=matches?0:1; s.clear_confirmed=matches?1:0;
    } else { /* CANCEL withdraws the pending clear lifecycle without deleting history. */
        s.clear_confirmed=0;
        /* A stale CANCEL must not acknowledge a newer event. */
        s.clear_unconfirmed=(latest_event(&s)==expected)?0:1;
    }
    return persist(d,&s);
}
int diagnostics_request_clear(struct diagnostics *d) { return diagnostics_apply_clear(d,DIAGNOSTICS_CLEAR_REQUEST,0); }
int diagnostics_confirm_clear(struct diagnostics *d)
{ struct diagnostics_state s; int ret=diagnostics_get_state(d,&s); return ret?ret:diagnostics_apply_clear(d,DIAGNOSTICS_CLEAR_CONFIRM,latest_event(&s)); }
int diagnostics_cancel_clear(struct diagnostics *d) { return diagnostics_apply_clear(d,DIAGNOSTICS_CLEAR_CANCEL,0); }
int diagnostics_clear_is_unconfirmed(const struct diagnostics *d)
{ if(!ready(d)) return 0; ram_lock(d); int yes=d->state.clear_unconfirmed!=0; ram_unlock(d); return yes; }

void diagnostics_note_storage_error(struct diagnostics *d)
{
    if(!ready(d)) return;
    ram_lock(d); d->state.reserved |= DIAGNOSTICS_STORAGE_ERROR_LATCH;
    d->state.aux_io.fault_bits |= DIAGNOSTICS_AUX_FAULT_STORAGE; ram_unlock(d);
}
