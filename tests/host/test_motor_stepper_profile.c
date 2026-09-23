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

static struct modbus_bus s_fake_bus;
static unsigned s_read_calls;
static unsigned s_write_calls;
static unsigned s_write_multiple_calls;
static unsigned s_broadcast_calls;
static unsigned s_transaction_calls;
static uint16_t s_last_write_address;

static void fake_bus_reset(void)
{
    s_read_calls = 0U;
    s_write_calls = 0U;
    s_write_multiple_calls = 0U;
    s_broadcast_calls = 0U;
    s_transaction_calls = 0U;
    s_last_write_address = 0U;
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
    } else if (count == 1U &&
               (address == REG_MODE || address == REG_CONTROLLER_STATE ||
                address == REG_ENABLE)) {
        data[0] = 0U;
    }
    return MODBUS_BUS_OK;
}

int modbus_bus_write_register(struct modbus_bus *bus, uint8_t slave_id,
                              uint16_t address, uint16_t value)
{
    (void)slave_id;
    (void)value;
    if (bus != &s_fake_bus) return MODBUS_BUS_ERR_INVALID;
    ++s_write_calls;
    ++s_transaction_calls;
    s_last_write_address = address;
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

static int start_stepper(struct motor_stepper *stepper,
                         enum motor_stepper_control_mode control_mode,
                         enum motor_stepper_feedback_type feedback_type,
                         motor_stepper_feature_mask_t feature_mask)
{
    static const struct motor_modbus_endpoint endpoint = {
        .bus = &s_fake_bus,
        .slave_id = 1U
    };
    const struct motor_stepper_config config = {
        .control_mode = control_mode,
        .feedback_type = feedback_type,
        .feature_mask = feature_mask
    };
    int ret = motor_stepper_init(stepper, "profile-test", &endpoint, &config);
    return ret == MOTOR_OK ? motor_init(&stepper->base) : ret;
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
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_ENCODER_POSITION) == 0U);
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_VELOCITY) == 0U);

    CHECK(motor_get_encoder_position(&stepper.base, &encoder_position) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(motor_get_velocity(&stepper.base, &velocity) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(encoder_position == INT64_C(0x12345678));
    CHECK(velocity == 5678);
    CHECK(s_transaction_calls == 0U);

    CHECK(motor_move_absolute(&stepper.base, 0) == MOTOR_ERR_RANGE);
    CHECK(s_transaction_calls == 0U);
    CHECK(!stepper.base.motion_requested);

    /* 绝对位置运动命令描述目标，不代表电机安装了绝对值编码器。 */
    CHECK(motor_move_absolute(&stepper.base, 42) == MOTOR_OK);
    CHECK(s_transaction_calls > 0U);
    CHECK(s_last_write_address == REG_ABSOLUTE_POSITION);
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
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_ENCODER_POSITION) == 0U);
    CHECK((stepper.base.capabilities & MOTOR_CAP_GET_VELOCITY) == 0U);
    CHECK(motor_get_encoder_position(&stepper.base, &encoder_position) ==
          MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(motor_get_velocity(&stepper.base, &velocity) == MOTOR_ERR_NOT_IMPLEMENTED);
    CHECK(encoder_position == 77);
    CHECK(velocity == 88);
    CHECK(s_transaction_calls == 0U);
    CHECK(stop_stepper(&stepper) == MOTOR_OK);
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

int main(void)
{
    CHECK(test_invalid_profile_combinations() == 0);
    CHECK(test_open_loop_without_feedback_and_absolute_command() == 0);
    CHECK(test_open_loop_hides_declared_feedback() == 0);
    CHECK(test_closed_loop_feedback_capabilities() == 0);
    CHECK(test_absolute_feedback_resolution_profiles() == 0);
    puts("motor stepper profile host tests passed");
    return 0;
}