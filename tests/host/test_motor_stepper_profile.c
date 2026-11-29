#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "modbus_bus.h"
#include "motor_base.h"
#include "motor_stepper.h"
#include "test_support.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
    return 1; } } while (0)

#define REG_MODE               0x6007U
#define REG_CONTROLLER_STATE   0x6001U
#define REG_ENABLE             0x6011U
#define REG_ENCODER_RESOLUTION 0x6054U
#define REG_ENCODER_POSITION   0x6089U
#define REG_REALTIME_SPEED     0x607FU
#define REG_ABSOLUTE_POSITION  0x6044U
#define STATE_BIT_BUSY         (UINT16_C(1) << 3)

static struct modbus_bus s_fake_bus;
static unsigned s_read_calls;
static unsigned s_write_calls;
static unsigned s_write_multiple_calls;
static unsigned s_broadcast_calls;
static unsigned s_transaction_calls;
static uint16_t s_last_write_address;
static uint16_t s_last_write_value;
static uint16_t s_fake_mode;
static bool s_fake_mode_write_updates_device;
static int s_fake_mode_read_error;
static uint16_t s_fake_controller_state;
static unsigned s_mode_read_calls;
static unsigned s_mode_write_calls;

static void fake_bus_reset(void)
{
    s_read_calls = 0U;
    s_write_calls = 0U;
    s_write_multiple_calls = 0U;
    s_broadcast_calls = 0U;
    s_transaction_calls = 0U;
    s_last_write_address = 0U;
    s_last_write_value = 0U;
    s_fake_mode = MOTOR_STEPPER_MODE_POSITION;
    s_fake_mode_write_updates_device = true;
    s_fake_mode_read_error = MODBUS_BUS_OK;
    s_fake_controller_state = 0U;
    s_mode_read_calls = 0U;
    s_mode_write_calls = 0U;
}

bool modbus_bus_is_initialized(const struct modbus_bus *bus)
{
    return bus == &s_fake_bus;
}

int modbus_bus_read_holding(struct modbus_bus *bus, uint8_t slave_id,
                            uint16_t address, uint16_t *data, uint16_t count)
{
    uint16_t i;
    (void)slave_id;
    if (bus != &s_fake_bus || data == NULL || count == 0U) {
        return MODBUS_BUS_ERR_INVALID;
    }
    ++s_read_calls;
    ++s_transaction_calls;
    for (i = 0U; i < count; ++i) {
        data[i] = 0U;
    }
    if (count >= 2U && address == REG_ENCODER_POSITION) {
        data[0] = 0U;
        data[1] = 0x2345U;
    } else if (count >= 2U && address == REG_REALTIME_SPEED) {
        data[0] = 0U;
        data[1] = 1234U;
    } else if (count == 1U && address == REG_MODE) {
        ++s_mode_read_calls;
        if (s_fake_mode_read_error != MODBUS_BUS_OK) {
            return s_fake_mode_read_error;
        }
        data[0] = s_fake_mode;
    } else if (count == 1U && address == REG_CONTROLLER_STATE) {
        data[0] = s_fake_controller_state;
    } else if (count == 1U && address == REG_ENABLE) {
        data[0] = 0U;
    }
    return MODBUS_BUS_OK;
}

int modbus_bus_write_register(struct modbus_bus *bus, uint8_t slave_id,
                              uint16_t address, uint16_t value)
{
    (void)slave_id;
    if (bus != &s_fake_bus) return MODBUS_BUS_ERR_INVALID;
    ++s_write_calls;
    ++s_transaction_calls;
    s_last_write_address = address;
    s_last_write_value = value;
    if (address == REG_MODE) {
        ++s_mode_write_calls;
        if (s_fake_mode_write_updates_device) {
            s_fake_mode = value;
        }
    }
    return MODBUS_BUS_OK;
}

int modbus_bus_write_registers(struct modbus_bus *bus, uint8_t slave_id,
                               uint16_t address, const uint16_t *data,
                               uint16_t count)
{
    (void)slave_id;
    if (bus != &s_fake_bus || data == NULL || count == 0U) {
        return MODBUS_BUS_ERR_INVALID;
    }
    ++s_write_multiple_calls;
    ++s_transaction_calls;
    s_last_write_address = address;
    return MODBUS_BUS_OK;
}

int modbus_bus_broadcast_write_register(struct modbus_bus *bus,
                                        uint16_t address, uint16_t value)
{
    (void)address;
    (void)value;
    if (bus != &s_fake_bus) return MODBUS_BUS_ERR_INVALID;
    ++s_broadcast_calls;
    ++s_transaction_calls;
    return MODBUS_BUS_OK;
}

int modbus_bus_raw_transaction(struct modbus_bus *bus,
                               struct modbus_raw_request *request)
{
    (void)request;
    if (bus != &s_fake_bus) return MODBUS_BUS_ERR_INVALID;
    ++s_transaction_calls;
    return MODBUS_BUS_ERR_IO;
}

static int start_stepper_with_modes(
    struct motor_stepper *stepper,
    enum motor_stepper_control_mode control_mode,
    enum motor_stepper_feedback_type feedback_type,
    enum motor_stepper_mode default_mode,
    uint32_t allowed_mode_mask,
    motor_stepper_feature_mask_t feature_mask)
{
    static const struct motor_modbus_endpoint endpoint = {
        .bus = &s_fake_bus,
        .slave_id = 1U
    };
    const struct motor_stepper_config config = {
        .control_mode = control_mode,
        .feedback_type = feedback_type,
        .default_mode = default_mode,
        .allowed_mode_mask = allowed_mode_mask,
        .feature_mask = feature_mask
    };
    int ret = motor_stepper_init(stepper, "profile-test", &endpoint, &config);
    return ret == MOTOR_OK ? motor_init(&stepper->base) : ret;
}

static int start_stepper(struct motor_stepper *stepper,
                         enum motor_stepper_control_mode control_mode,
                         enum motor_stepper_feedback_type feedback_type,
                         motor_stepper_feature_mask_t feature_mask)
{
    return start_stepper_with_modes(
        stepper, control_mode, feedback_type, MOTOR_STEPPER_MODE_POSITION,
        MOTOR_STEPPER_MODE_MASK_ALL, feature_mask);
}

static int stop_stepper(struct motor_stepper *stepper)
{
    return motor_deinit(&stepper->base);
}

static int test_invalid_profile_combinations(void)
{
    struct motor_stepper stepper = {0};
    int ret;

    fake_freertos_reset();
    fake_bus_reset();
    ret = start_stepper(&stepper, MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
                        MOTOR_STEPPER_FEEDBACK_NONE,
                        MOTOR_STEPPER_FEATURE_CLOSED_LOOP);
    CHECK(ret == MOTOR_ERR_INVALID);
    CHECK(!stepper.base.is_constructed);
    CHECK(fake_mutex_created == 0U);
    CHECK(s_transaction_calls == 0U);

    ret = start_stepper(&stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
                        (enum motor_stepper_feedback_type)99, 0U);
    CHECK(ret == MOTOR_ERR_INVALID);
    CHECK(!stepper.base.is_constructed);
    CHECK(s_transaction_calls == 0U);
    return 0;
}

static int test_open_loop_without_feedback_and_absolute_command(void)
{
    struct motor_stepper stepper = {0};
    int64_t encoder_position = INT64_C(0x12345678);
    int32_t velocity = 5678;
    unsigned transactions_before;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper(&stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
                        MOTOR_STEPPER_FEEDBACK_NONE, 0U) == MOTOR_OK);
    transactions_before = s_transaction_calls;
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_ENCODER_POSITION) == 0U);
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_VELOCITY) == 0U);

    CHECK(motor_get_encoder_position(&stepper.base, &encoder_position) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(motor_get_velocity(&stepper.base, &velocity) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(encoder_position == INT64_C(0x12345678));
    CHECK(velocity == 5678);
    CHECK(s_transaction_calls == transactions_before);

    CHECK(motor_move_absolute(&stepper.base, 0) == MOTOR_ERR_RANGE);
    CHECK(s_transaction_calls == transactions_before);
    CHECK(!stepper.base.motion_requested);

    /* 绝对位置运动命令描述目标，不代表电机安装了绝对值编码器。
     * 32 位写入现为两条 0x06（先高字后低字）。 */
    CHECK(motor_move_absolute(&stepper.base, 42) == MOTOR_OK);
    CHECK(s_transaction_calls > 0U);
    CHECK(s_last_write_address == REG_ABSOLUTE_POSITION + 1U);
    CHECK(stepper.base.motion_requested);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_open_loop_hides_declared_feedback(void)
{
    struct motor_stepper stepper = {0};
    int64_t encoder_position = 77;
    int32_t velocity = 88;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper(&stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
                        MOTOR_STEPPER_FEEDBACK_INCREMENTAL, 0U) == MOTOR_OK);
    unsigned transactions_before = s_transaction_calls;
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_ENCODER_POSITION) == 0U);
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_VELOCITY) == 0U);
    CHECK(motor_get_encoder_position(&stepper.base, &encoder_position) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(motor_get_velocity(&stepper.base, &velocity) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(encoder_position == 77);
    CHECK(velocity == 88);
    CHECK(s_transaction_calls == transactions_before);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_mode_initialization_uses_actual_device_value(void)
{
    struct motor_stepper stepper = {0};
    uint32_t mode = UINT32_MAX;

    fake_freertos_reset();
    fake_bus_reset();
    s_fake_mode = MOTOR_STEPPER_MODE_SPEED;
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_POSITION | MOTOR_STEPPER_MODE_MASK_SPEED,
              0U) == MOTOR_OK);
    CHECK(s_mode_read_calls == 1U);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_SPEED);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U);

    /* 初始化已缓存真实模式，读取模式不应重复访问设备。 */
    CHECK(motor_get_mode(&stepper.base, &mode) == MOTOR_OK);
    CHECK(mode == MOTOR_STEPPER_MODE_SPEED);
    CHECK(s_mode_read_calls == 1U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_all_valid_modes_round_trip(void)
{
    static const enum motor_stepper_mode modes[] = {
        MOTOR_STEPPER_MODE_POSITION,
        MOTOR_STEPPER_MODE_SPEED,
        MOTOR_STEPPER_MODE_PP,
        MOTOR_STEPPER_MODE_PV
    };
    size_t i;

    for (i = 0U; i < sizeof(modes) / sizeof(modes[0]); ++i) {
        struct motor_stepper stepper = {0};
        uint32_t mode = UINT32_MAX;
        unsigned transactions_before;

        fake_freertos_reset();
        fake_bus_reset();
        CHECK(start_stepper_with_modes(
                  &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
                  MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
                  MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_OK);

        transactions_before = s_transaction_calls;
        CHECK(motor_set_mode(&stepper.base, modes[i]) == MOTOR_OK);
        CHECK(s_mode_write_calls == 1U);
        CHECK(s_last_write_address == REG_MODE);
        CHECK(s_transaction_calls > transactions_before);
        CHECK(stepper.cached_mode == (uint32_t)modes[i]);
        CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U);

        /* 写后读回得到的缓存值就是 GET_MODE 返回的设备实际模式。 */
        CHECK(motor_get_mode(&stepper.base, &mode) == MOTOR_OK);
        CHECK(mode == (uint32_t)modes[i]);
        CHECK(s_mode_read_calls == 2U); /* 初始化读取 + 写后读回。 */
        CHECK(stop_stepper(&stepper) == MOTOR_OK);
    }
    return 0;
}

static int test_invalid_mode_does_not_write(void)
{
    struct motor_stepper stepper = {0};
    unsigned transactions_before;
    unsigned writes_before;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_OK);
    transactions_before = s_transaction_calls;
    writes_before = s_mode_write_calls;

    CHECK(motor_set_mode(&stepper.base, UINT32_C(2)) == MOTOR_ERR_RANGE);
    CHECK(s_mode_write_calls == writes_before);
    CHECK(s_transaction_calls == transactions_before);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_POSITION);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_disallowed_mode_does_not_write(void)
{
    struct motor_stepper stepper = {0};
    unsigned transactions_before;
    unsigned writes_before;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_POSITION | MOTOR_STEPPER_MODE_MASK_SPEED,
              0U) == MOTOR_OK);
    transactions_before = s_transaction_calls;
    writes_before = s_mode_write_calls;

    CHECK(motor_set_mode(&stepper.base, MOTOR_STEPPER_MODE_PP) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(s_mode_write_calls == writes_before);
    CHECK(s_transaction_calls == transactions_before);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_POSITION);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_mode_change_requires_idle(void)
{
    struct motor_stepper stepper = {0};
    unsigned transactions_before;
    unsigned writes_before;

    fake_freertos_reset();
    fake_bus_reset();
    s_fake_controller_state = STATE_BIT_BUSY;
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_OK);
    transactions_before = s_transaction_calls;
    writes_before = s_mode_write_calls;

    CHECK(motor_set_mode(&stepper.base, MOTOR_STEPPER_MODE_SPEED) ==
          MOTOR_ERR_BUSY);
    CHECK(s_mode_write_calls == writes_before);
    /* 非 BUSY 策略需要读取控制器状态，但不能写 0x6007。 */
    CHECK(s_transaction_calls == transactions_before + 1U);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_POSITION);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_mode_write_readback_updates_cache_only_on_success(void)
{
    struct motor_stepper stepper = {0};
    unsigned transactions_before;
    unsigned mode_reads_before;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_OK);
    transactions_before = s_transaction_calls;
    mode_reads_before = s_mode_read_calls;

    CHECK(motor_set_mode(&stepper.base, MOTOR_STEPPER_MODE_SPEED) == MOTOR_OK);
    CHECK(s_mode_write_calls == 1U);
    CHECK(s_mode_read_calls == mode_reads_before + 1U);
    CHECK(s_transaction_calls == transactions_before + 3U);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_SPEED);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_mode_readback_mismatch_invalidates_cache(void)
{
    struct motor_stepper stepper = {0};
    unsigned mode_reads_before;

    fake_freertos_reset();
    fake_bus_reset();
    s_fake_mode_write_updates_device = false;
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_OK);
    mode_reads_before = s_mode_read_calls;

    CHECK(motor_set_mode(&stepper.base, MOTOR_STEPPER_MODE_SPEED) ==
          MOTOR_ERR_PROTOCOL);
    CHECK(s_mode_write_calls == 1U);
    CHECK(s_mode_read_calls == mode_reads_before + 1U);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_POSITION);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) == 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_mode_readback_failure_does_not_update_cache(void)
{
    struct motor_stepper stepper = {0};
    unsigned mode_reads_before;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_OK);
    mode_reads_before = s_mode_read_calls;
    s_fake_mode_read_error = MODBUS_BUS_ERR_IO;

    CHECK(motor_set_mode(&stepper.base, MOTOR_STEPPER_MODE_SPEED) ==
          MOTOR_ERR_IO);
    CHECK(s_mode_write_calls == 1U);
    CHECK(s_mode_read_calls == mode_reads_before + 1U);
    CHECK(stepper.cached_mode == MOTOR_STEPPER_MODE_POSITION);
    CHECK((stepper.cache_valid_fields & MOTOR_CACHE_VALID_MODE) == 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_mode_configuration_validation(void)
{
    struct motor_stepper stepper = {0};

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, (enum motor_stepper_mode)2,
              MOTOR_STEPPER_MODE_MASK_ALL, 0U) == MOTOR_ERR_INVALID);
    CHECK(!stepper.base.is_constructed);
    CHECK(fake_mutex_created == 0U);
    CHECK(s_transaction_calls == 0U);

    fake_freertos_reset();
    fake_bus_reset();
    memset(&stepper, 0, sizeof(stepper));
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_POSITION,
              MOTOR_STEPPER_MODE_MASK_ALL | (UINT32_C(1) << 8),
              0U) == MOTOR_ERR_INVALID);
    CHECK(!stepper.base.is_constructed);
    CHECK(fake_mutex_created == 0U);
    CHECK(s_transaction_calls == 0U);

    fake_freertos_reset();
    fake_bus_reset();
    memset(&stepper, 0, sizeof(stepper));
    CHECK(start_stepper_with_modes(
              &stepper, MOTOR_STEPPER_CONTROL_OPEN_LOOP,
              MOTOR_STEPPER_FEEDBACK_NONE, MOTOR_STEPPER_MODE_SPEED,
              MOTOR_STEPPER_MODE_MASK_POSITION, 0U) == MOTOR_ERR_INVALID);
    CHECK(!stepper.base.is_constructed);
    CHECK(fake_mutex_created == 0U);
    CHECK(s_transaction_calls == 0U);
    return 0;
}

static int test_closed_loop_feedback_capabilities(void)
{
    struct motor_stepper stepper = {0};
    const struct motor_stepper_extension *extension = NULL;
    int64_t encoder_position = -1;
    int32_t velocity = -1;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_stepper(&stepper, MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
                        MOTOR_STEPPER_FEEDBACK_INCREMENTAL,
                        MOTOR_STEPPER_FEATURE_CLOSED_LOOP) == MOTOR_OK);
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_ENCODER_POSITION) != 0U);
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_VELOCITY) != 0U);
    CHECK(motor_stepper_get_extension(&stepper.base, &extension) == MOTOR_OK);
    CHECK(extension != NULL && extension->closed_loop != NULL);

    CHECK(motor_get_encoder_position(&stepper.base, &encoder_position) == MOTOR_OK);
    CHECK(encoder_position == 0x2345);
    CHECK(motor_get_velocity(&stepper.base, &velocity) == MOTOR_OK);
    CHECK(velocity == 1234);

    /* 增量式分辨率必须符合手册列表；拒绝值时不产生总线请求。 */
    {
        unsigned before = s_transaction_calls;
        CHECK(extension->closed_loop->write_encoder_resolution(&stepper.base, 14U) ==
              MOTOR_ERR_RANGE);
        CHECK(s_transaction_calls == before);
    }
    CHECK(extension->closed_loop->write_encoder_resolution(&stepper.base, 400U) ==
          MOTOR_OK);
    CHECK(s_last_write_address == REG_ENCODER_RESOLUTION);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

static int test_absolute_feedback_resolution_profiles(void)
{
    const enum motor_stepper_feedback_type profiles[] = {
        MOTOR_STEPPER_FEEDBACK_ABSOLUTE_SINGLE_TURN,
        MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN
    };
    size_t i;

    for (i = 0U; i < sizeof(profiles) / sizeof(profiles[0]); ++i) {
        struct motor_stepper stepper = {0};
        const struct motor_stepper_extension *extension = NULL;
        unsigned before;

        fake_freertos_reset();
        fake_bus_reset();
        CHECK(start_stepper(&stepper, MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
                            profiles[i], MOTOR_STEPPER_FEATURE_CLOSED_LOOP) == MOTOR_OK);
        CHECK((stepper.base.capabilities & MOTOR_CAP_GET_ENCODER_POSITION) != 0U);
        CHECK((stepper.base.capabilities & MOTOR_CAP_GET_VELOCITY) != 0U);
        CHECK(motor_stepper_get_extension(&stepper.base, &extension) == MOTOR_OK);
        CHECK(extension != NULL && extension->closed_loop != NULL);

        before = s_transaction_calls;
        CHECK(extension->closed_loop->write_encoder_resolution(&stepper.base, 13U) ==
              MOTOR_ERR_RANGE);
        CHECK(s_transaction_calls == before);
        CHECK(extension->closed_loop->write_encoder_resolution(&stepper.base, 14U) ==
              MOTOR_OK);
        CHECK(s_last_write_address == REG_ENCODER_RESOLUTION);
        CHECK(stop_stepper(&stepper) == MOTOR_OK);
    }
    return 0;
}

static int test_move_relative_degrees_conversion(void)
{
    static const struct motor_modbus_endpoint endpoint = {
        .bus = &s_fake_bus, .slave_id = 1U
    };
    struct motor_stepper stepper;
    int ret;

    /* 10:1 减速比：90° = 40960 计数。 */
    {
        const struct motor_stepper_config config = {
            .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
            .feedback_type = MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN,
            .default_mode = MOTOR_STEPPER_MODE_POSITION,
            .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
            .feature_mask = MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
            .reduction_num = 10U,
            .reduction_den = 1U
        };
        fake_bus_reset();
        memset(&stepper, 0, sizeof(stepper));
        CHECK(motor_stepper_init(&stepper, "deg", &endpoint, &config) == MOTOR_OK);
        CHECK(motor_init(&stepper.base) == MOTOR_OK);
        CHECK(motor_move_relative_degrees(&stepper.base, 90) == MOTOR_OK);
        CHECK(s_last_write_address == 0x6045U);
        CHECK(s_last_write_value == 40960U);
        CHECK(stepper.base.motion_requested);
        CHECK(stop_stepper(&stepper) == MOTOR_OK);
    }

    /* 负角度 = 反方向，量值相同；0 角度拒绝。 */
    {
        const struct motor_stepper_config config = {
            .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
            .feedback_type = MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN,
            .default_mode = MOTOR_STEPPER_MODE_POSITION,
            .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
            .feature_mask = MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
            .reduction_num = 10U,
            .reduction_den = 1U
        };
        fake_bus_reset();
        memset(&stepper, 0, sizeof(stepper));
        CHECK(motor_stepper_init(&stepper, "deg", &endpoint, &config) == MOTOR_OK);
        CHECK(motor_init(&stepper.base) == MOTOR_OK);
        CHECK(motor_move_relative_degrees(&stepper.base, -90) == MOTOR_OK);
        CHECK(s_last_write_value == 24576U);
        CHECK(motor_move_relative_degrees(&stepper.base, 0) == MOTOR_ERR_RANGE);
        CHECK(stop_stepper(&stepper) == MOTOR_OK);
    }

    /* 1:1 减速比：90° = 4096 计数。 */
    {
        const struct motor_stepper_config config = {
            .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
            .feedback_type = MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN,
            .default_mode = MOTOR_STEPPER_MODE_POSITION,
            .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
            .feature_mask = MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
            .reduction_num = 1U,
            .reduction_den = 1U
        };
        fake_bus_reset();
        memset(&stepper, 0, sizeof(stepper));
        CHECK(motor_stepper_init(&stepper, "deg", &endpoint, &config) == MOTOR_OK);
        CHECK(motor_init(&stepper.base) == MOTOR_OK);
        CHECK(motor_move_relative_degrees(&stepper.base, 90) == MOTOR_OK);
        CHECK(s_last_write_value == 4096U);
        CHECK(stop_stepper(&stepper) == MOTOR_OK);
    }

    (void)ret;
    return 0;
}

static int test_set_zero_and_absolute_degrees(void)
{
    static const struct motor_modbus_endpoint endpoint = {
        .bus = &s_fake_bus, .slave_id = 1U
    };
    const struct motor_stepper_config config = {
        .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
        .feedback_type = MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN,
        .default_mode = MOTOR_STEPPER_MODE_POSITION,
        .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
        .feature_mask = MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
        .reduction_num = 10U,
        .reduction_den = 1U
    };
    struct motor_stepper stepper;

    fake_bus_reset();
    memset(&stepper, 0, sizeof(stepper));
    CHECK(motor_stepper_init(&stepper, "deg", &endpoint, &config) == MOTOR_OK);
    CHECK(motor_init(&stepper.base) == MOTOR_OK);

    /* 未 SET_ZERO 前，绝对角度移动必须报 NOT_INITIALIZED。 */
    CHECK(motor_move_absolute_degrees(&stepper.base, 90) == MOTOR_ERR_NOT_INITIALIZED);

    /* SET_ZERO 记录当前位置（fake 读回 0）为零点。 */
    CHECK(motor_set_zero(&stepper.base) == MOTOR_OK);
    CHECK(motor_move_absolute_degrees(&stepper.base, 90) == MOTOR_OK);
    CHECK(s_last_write_address == 0x6045U);
    CHECK(s_last_write_value == 40960U);
    CHECK(stepper.base.motion_requested);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
    return 0;
}

int main(void)
{
    CHECK(test_invalid_profile_combinations() == 0);
    CHECK(test_open_loop_without_feedback_and_absolute_command() == 0);
    CHECK(test_open_loop_hides_declared_feedback() == 0);
    CHECK(test_mode_initialization_uses_actual_device_value() == 0);
    CHECK(test_all_valid_modes_round_trip() == 0);
    CHECK(test_invalid_mode_does_not_write() == 0);
    CHECK(test_disallowed_mode_does_not_write() == 0);
    CHECK(test_mode_change_requires_idle() == 0);
    CHECK(test_mode_write_readback_updates_cache_only_on_success() == 0);
    CHECK(test_mode_readback_mismatch_invalidates_cache() == 0);
    CHECK(test_mode_readback_failure_does_not_update_cache() == 0);
    CHECK(test_mode_configuration_validation() == 0);
    CHECK(test_closed_loop_feedback_capabilities() == 0);
    CHECK(test_absolute_feedback_resolution_profiles() == 0);
    CHECK(test_move_relative_degrees_conversion() == 0);
    CHECK(test_set_zero_and_absolute_degrees() == 0);
    puts("motor stepper profile host tests passed");
    return 0;
}
