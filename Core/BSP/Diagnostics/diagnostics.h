/**
 * @file diagnostics.h
 * @brief 独立的诊断快照、历史记录和可注入存储抽象。
 *
 * 本模块不依赖 Host 协议、FreeRTOS 或具体 SPI 驱动。storage ops 是唯一的
 * 持久化边界；板级代码可以把它连接到 W25Q64，但本模块本身不声称已经接入
 * 真实 SPI。
 */
#ifndef DIAGNOSTICS_H
#define DIAGNOSTICS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DIAGNOSTICS_AXIS_COUNT                 (3U)
#define DIAGNOSTICS_MOTION_HISTORY_CAPACITY    (2U)
#define DIAGNOSTICS_EVENT_HISTORY_CAPACITY     (8U)
#define DIAGNOSTICS_STORAGE_SLOT_COUNT         (8U)

#define DIAGNOSTICS_RECORD_MAGIC               UINT32_C(0x44494147)
#define DIAGNOSTICS_RECORD_VERSION             UINT16_C(2)
#define DIAGNOSTICS_RECORD_COMMIT_VALUE        UINT8_C(0xA5)

/* 与 motor_status 的 valid_fields 语义保持一致：0 是有效的真实反馈值。 */
#define DIAGNOSTICS_STATUS_VALID_POSITION      UINT32_C(1 << 0)
#define DIAGNOSTICS_STATUS_VALID_VELOCITY      UINT32_C(1 << 1)
#define DIAGNOSTICS_STATUS_VALID_CURRENT       UINT32_C(1 << 2)
#define DIAGNOSTICS_STATUS_VALID_TEMPERATURE   UINT32_C(1 << 3)
#define DIAGNOSTICS_STATUS_VALID_ALARM         UINT32_C(1 << 4)

/* 与 motor_status 的 state_flags 语义保持一致，不与 valid_fields 混用。 */
#define DIAGNOSTICS_STATE_ENABLED              UINT32_C(1 << 0)
#define DIAGNOSTICS_STATE_RUNNING              UINT32_C(1 << 1)
#define DIAGNOSTICS_STATE_FAULT                UINT32_C(1 << 2)
#define DIAGNOSTICS_STATE_HOMING               UINT32_C(1 << 3)
#define DIAGNOSTICS_STATE_BUSY                 UINT32_C(1 << 4)

#define DIAGNOSTICS_AXIS_NONE                  UINT8_C(0xFF)

enum diagnostics_result {
    DIAGNOSTICS_OK = 0,
    DIAGNOSTICS_ERR_INVALID = -1,
    DIAGNOSTICS_ERR_NOT_INITIALIZED = -2,
    DIAGNOSTICS_ERR_STORAGE = -3,
    DIAGNOSTICS_ERR_NOT_FOUND = -4,
    DIAGNOSTICS_ERR_RANGE = -5,
    DIAGNOSTICS_ERR_BUSY = -6,
    DIAGNOSTICS_ERR_QUEUE_FULL = -7,
};

enum diagnostics_motion_command_type {
    DIAGNOSTICS_MOTION_NONE = 0,
    DIAGNOSTICS_MOTION_MOVE_RELATIVE = 1,
    DIAGNOSTICS_MOTION_MOVE_ABSOLUTE = 2,
    DIAGNOSTICS_MOTION_SET_VELOCITY = 3,
    DIAGNOSTICS_MOTION_SET_ACCELERATION = 4,
    DIAGNOSTICS_MOTION_SET_DECELERATION = 5,
    DIAGNOSTICS_MOTION_HOME = 6,
    DIAGNOSTICS_MOTION_STOP = 7,
    DIAGNOSTICS_MOTION_ENABLE = 8,
    DIAGNOSTICS_MOTION_DISABLE = 9,
    DIAGNOSTICS_MOTION_STOP_ALL = 10,
    /* Internal auxiliary history extension; wire document currently ends at 10. */
    DIAGNOSTICS_MOTION_AUX_FORWARD = 11,
    DIAGNOSTICS_MOTION_AUX_REVERSE = 12,
    DIAGNOSTICS_MOTION_AUX_STOP = 13,
    DIAGNOSTICS_MOTION_SET_DC_OUTPUT = 14,
    DIAGNOSTICS_MOTION_SET_VEHICLE = 15,
};

enum diagnostics_event_type {
    DIAGNOSTICS_EVENT_NONE = 0,
    DIAGNOSTICS_EVENT_FAULT = 1,
    DIAGNOSTICS_EVENT_RESET = 2,
    DIAGNOSTICS_EVENT_IWDG = 3,
    DIAGNOSTICS_EVENT_HOST_DISCONNECT = 4,
    DIAGNOSTICS_EVENT_STOP_FAILURE = 5,
};

/* 三轴反馈快照：字段名和有效性/状态语义对应 motor_status。 */
struct diagnostics_axis_status {
    uint32_t valid_fields;
    uint32_t state_flags;
    uint32_t alarm_code;
    int64_t position;
    int32_t velocity;
    int32_t current;
    int32_t temperature;
};

/* 辅助 IO 快照位定义；保留高位供后续板级输入扩展。 */
#define DIAGNOSTICS_AUX_INPUT_FORWARD (UINT32_C(1) << 0)
#define DIAGNOSTICS_AUX_INPUT_REVERSE (UINT32_C(1) << 1)
#define DIAGNOSTICS_AUX_INPUT_DEAD_TIME (UINT32_C(1) << 2)
#define DIAGNOSTICS_AUX_OUTPUT_Q0_0 (UINT32_C(1) << 0)
#define DIAGNOSTICS_AUX_OUTPUT_Q0_1 (UINT32_C(1) << 1)
#define DIAGNOSTICS_AUX_OUTPUT_CAMERA_LIGHT (UINT32_C(1) << 2)
#define DIAGNOSTICS_AUX_FAULT_LAST_ERROR (UINT32_C(1) << 0)
#define DIAGNOSTICS_AUX_FAULT_Q0_0_UNCONFIGURED (UINT32_C(1) << 1)
#define DIAGNOSTICS_AUX_FAULT_Q0_1_UNCONFIGURED (UINT32_C(1) << 2)
#define DIAGNOSTICS_AUX_FAULT_CAMERA_LIGHT_UNCONFIGURED (UINT32_C(1) << 3)

#define DIAGNOSTICS_LOGICAL_AXIS_COUNT (4U)
#define DIAGNOSTICS_HOST_SEQUENCE_UNKNOWN UINT32_MAX
#define DIAGNOSTICS_STORAGE_ERROR_LATCH UINT8_C(1)
#define DIAGNOSTICS_AUX_FAULT_STORAGE (UINT32_C(1) << 4)
#define DIAGNOSTICS_DC_VALID_STATE   (UINT32_C(1) << 0)
#define DIAGNOSTICS_DC_VALID_TARGET  (UINT32_C(1) << 1)
#define DIAGNOSTICS_DC_VALID_VOLTAGE (UINT32_C(1) << 2)
#define DIAGNOSTICS_DC_VALID_FAULT   (UINT32_C(1) << 3)
struct dc_motor_snapshot;
struct diagnostics_dc_status {
    uint32_t valid_fields, state_flags, target_rpm;
    uint32_t voltage_mV, fault_code, snapshot_age_ms;
};

struct diagnostics_aux_io_state {
    uint32_t input_bits;
    uint32_t output_bits;
    uint32_t fault_bits;
};

struct diagnostics_motion_command {
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint8_t axis;
    uint8_t type;
    uint16_t reserved;
    int64_t position;
    int32_t velocity;
    uint32_t acceleration;
    uint32_t deceleration;
    int32_t result;
};

struct diagnostics_event {
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint8_t type;
    uint8_t axis;
    uint16_t reserved;
    uint32_t code;
    int32_t detail;
};

/*
 * 这是模块的完整持久化数据模型。head 是下一个写入位置；age=0 的记录
 * 是最新记录，历史数组本身不会因为 CLEAR 被删除。
 */
struct diagnostics_state {
    uint32_t sequence;
    struct diagnostics_axis_status axes[DIAGNOSTICS_AXIS_COUNT];
    struct diagnostics_dc_status dc;
    struct diagnostics_aux_io_state aux_io;
    struct diagnostics_motion_command motion_history[
        DIAGNOSTICS_MOTION_HISTORY_CAPACITY];
    uint8_t motion_history_count;
    uint8_t motion_history_head;
    uint8_t event_history_count;
    uint8_t event_history_head;
    struct diagnostics_event event_history[DIAGNOSTICS_EVENT_HISTORY_CAPACITY];
    uint8_t clear_requested;
    uint8_t clear_unconfirmed;
    uint8_t clear_confirmed;
    uint8_t reserved;
};

/* Flash V2 is a fixed LE byte record, independent of compiler padding.
 * Payload: sequence4/axes96/DC24/aux12/motions72/counts4/events160/flags4.
 * CRC covers payload376, commit at16 is programmed last and read back. */
#define DIAGNOSTICS_STORAGE_PAYLOAD_SIZE (376U)
#define DIAGNOSTICS_STORAGE_SLOT_SIZE (396U)
#define DIAGNOSTICS_STORAGE_REQUIRED_SIZE \
    ((size_t)DIAGNOSTICS_STORAGE_SLOT_COUNT * DIAGNOSTICS_STORAGE_SLOT_SIZE)
#define DIAGNOSTICS_RECORD_COMMIT_OFFSET (16U)
#define DIAGNOSTICS_RECORD_CRC_OFFSET (12U)
struct diagnostics_storage_record { uint8_t bytes[DIAGNOSTICS_STORAGE_SLOT_SIZE]; };
/* Frozen STM32 V1 ABI: header20 + padding4 + state392. */
#define DIAGNOSTICS_LEGACY_SLOT_SIZE (416U)
#define DIAGNOSTICS_LEGACY_STATE_OFFSET (24U)
#define DIAGNOSTICS_LEGACY_STATE_SIZE (392U)
int diagnostics_decode_record(const struct diagnostics_storage_record *, struct diagnostics_state *);
int diagnostics_decode_legacy(const uint8_t record[DIAGNOSTICS_LEGACY_SLOT_SIZE], struct diagnostics_state *);

typedef int (*diagnostics_storage_read_fn)(void *context,
                                           uint32_t address,
                                           void *data,
                                           size_t length);
typedef int (*diagnostics_storage_write_fn)(void *context,
                                            uint32_t address,
                                            const void *data,
                                            size_t length);
typedef int (*diagnostics_storage_erase_fn)(void *context,
                                            uint32_t address,
                                            size_t length);

struct diagnostics_storage_ops {
    diagnostics_storage_read_fn read;
    diagnostics_storage_write_fn write;
    diagnostics_storage_erase_fn erase;
    /* Optional read-only V1 bank. slot is a physical bank index, not V2 bytes. */
    int (*read_legacy)(void *context, uint32_t slot, void *data, size_t length);
};

struct diagnostics_storage {
    const struct diagnostics_storage_ops *ops;
    void *context;
    size_t capacity;
};

typedef void (*diagnostics_lock_fn)(void *context);

struct diagnostics {
    struct diagnostics_storage storage;
    struct diagnostics_state state;
    uint32_t next_sequence;
    uint32_t next_slot;
    size_t invalid_record_count;
    uint8_t initialized;
    uint8_t persistence_busy;
    uint8_t migration_pending;   /* 旧格式迁移待落盘（延后写入用） */
    uint8_t defer_writes;        /* 1 = 本次 init 内不写 Flash（调度器启动前场景） */
    uint8_t dc_snapshot_valid;
    uint32_t dc_snapshot_ms;
    diagnostics_lock_fn lock, unlock;
    void *lock_context;
};

/* Bind before concurrent use. Locks protect RAM only, never storage I/O. */
/* Compatibility setter for callers that cannot use diagnostics_init_deferred().
 * Prefer the explicit deferred initializer for startup-before-scheduler code. */
void diagnostics_set_defer_writes(struct diagnostics *d, int defer);
/* 在安全上下文完成被延后的旧格式迁移写入；无待处理项时返回 OK。 */
int diagnostics_complete_migration(struct diagnostics *d);
int diagnostics_bind_lock(struct diagnostics *, diagnostics_lock_fn,
                          diagnostics_lock_fn, void *context);
int diagnostics_checkpoint(struct diagnostics *);
/* Sticky RAM evidence; snapshot setters and forgotten completions cannot erase it. */
void diagnostics_note_storage_error(struct diagnostics *);
int diagnostics_update_dc_status(struct diagnostics *,
                                 const struct dc_motor_snapshot *, uint32_t now_ms);
int diagnostics_get_dc_status(const struct diagnostics *, uint32_t now_ms,
                              struct diagnostics_dc_status *);
/* Clear confirmation only acknowledges the event observed by REQUEST. */
enum diagnostics_clear_operation {
    DIAGNOSTICS_CLEAR_REQUEST = 1,
    DIAGNOSTICS_CLEAR_CONFIRM = 2,
    DIAGNOSTICS_CLEAR_CANCEL = 3
};
int diagnostics_apply_clear(struct diagnostics *, enum diagnostics_clear_operation,
                            uint32_t expected_event_sequence);

uint32_t diagnostics_crc32(const void *data, size_t length);

int diagnostics_init(struct diagnostics *diagnostics,
                     const struct diagnostics_storage *storage);
/* Initialize without writing a legacy migration record. The pending migration
 * must later be completed by the storage owner. */
int diagnostics_init_deferred(struct diagnostics *diagnostics,
                              const struct diagnostics_storage *storage);

int diagnostics_get_state(const struct diagnostics *diagnostics,
                          struct diagnostics_state *state);
/* Copy the RAM snapshot and refresh the live axis-4 age when a valid sample
 * has been received. Persisted history remains unchanged when no live sample
 * is available (for example immediately after reset). */
int diagnostics_get_state_at(const struct diagnostics *diagnostics,
                             uint32_t now_ms,
                             struct diagnostics_state *state);
int diagnostics_get_axis_status(const struct diagnostics *diagnostics,
                                uint8_t axis,
                                struct diagnostics_axis_status *status);
int diagnostics_get_aux_io(const struct diagnostics *diagnostics,
                           struct diagnostics_aux_io_state *aux_io);
uint32_t diagnostics_get_sequence(const struct diagnostics *diagnostics);
size_t diagnostics_get_invalid_record_count(
    const struct diagnostics *diagnostics);

int diagnostics_set_snapshot(
    struct diagnostics *diagnostics,
    const struct diagnostics_axis_status axes[DIAGNOSTICS_AXIS_COUNT],
    const struct diagnostics_aux_io_state *aux_io);
int diagnostics_update_axis_status(struct diagnostics *diagnostics,
                                   uint8_t axis,
                                   const struct diagnostics_axis_status *status);
int diagnostics_update_aux_io(struct diagnostics *diagnostics,
                              const struct diagnostics_aux_io_state *aux_io);

int diagnostics_record_motion_command(
    struct diagnostics *diagnostics,
    const struct diagnostics_motion_command *command);
size_t diagnostics_motion_command_count(
    const struct diagnostics *diagnostics);
int diagnostics_get_motion_command(const struct diagnostics *diagnostics,
                                   size_t age,
                                   struct diagnostics_motion_command *command);

int diagnostics_record_event(struct diagnostics *diagnostics,
                             const struct diagnostics_event *event);
int diagnostics_record_fault(struct diagnostics *diagnostics,
                             uint32_t timestamp_ms,
                             uint8_t axis,
                             uint32_t fault_code,
                             int32_t detail);
int diagnostics_record_reset(struct diagnostics *diagnostics,
                              uint32_t timestamp_ms,
                              uint32_t reset_code,
                              int32_t detail);
int diagnostics_record_iwdg(struct diagnostics *diagnostics,
                            uint32_t timestamp_ms,
                            int32_t detail);
int diagnostics_record_host_disconnect(struct diagnostics *diagnostics,
                                       uint32_t timestamp_ms,
                                       int32_t detail);
int diagnostics_record_stop_failure(struct diagnostics *diagnostics,
                                     uint32_t timestamp_ms,
                                     uint8_t axis,
                                     uint32_t stop_code,
                                     int32_t detail);
size_t diagnostics_event_count(const struct diagnostics *diagnostics);
int diagnostics_get_event(const struct diagnostics *diagnostics,
                          size_t age,
                          struct diagnostics_event *event);

/* Legacy direct persistence APIs: boot/tests/StorageTask only, never HostTask. */
int diagnostics_request_clear(struct diagnostics *diagnostics);
int diagnostics_confirm_clear(struct diagnostics *diagnostics);
int diagnostics_cancel_clear(struct diagnostics *diagnostics);
int diagnostics_clear_is_unconfirmed(const struct diagnostics *diagnostics);

#ifdef __cplusplus
}
#endif

#endif /* DIAGNOSTICS_H */
