#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "modbus_bus.h"
#include "motor_base.h"
#include "motor_era.h"
#include "motor_era_protocol.h"
#include "test_support.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\\n", __FILE__, __LINE__, #expr); \
    return 1; } } while (0)

#define REG_ENABLE       0x01U
#define REG_TARGET_SPEED 0x02U
#define REG_ALARM        0x0EU
#define REG_CURRENT      0x0FU
#define REG_REAL_SPEED   0x10U
#define REG_TEMPERATURE  0x12U
#define REG_POSITION     0x16U

static struct modbus_bus s_fake_bus;
static int s_read_result;
static int s_write_result;
static int s_raw_result;
static unsigned s_read_calls;
static unsigned s_write_calls;
static unsigned s_raw_calls;
static uint16_t s_last_read_address;
static uint16_t s_last_write_address;
static uint16_t s_last_write_value;
static uint8_t s_last_raw_function;
static uint16_t s_position_low;
static uint16_t s_position_high;
static uint16_t s_enable;
static uint16_t s_alarm;
static uint16_t s_current;
static uint16_t s_temperature;
static int16_t s_real_speed_raw;
static int32_t s_raw_echo_position;

static void fake_bus_reset(void)
{
    memset(&s_fake_bus, 0, sizeof(s_fake_bus));
    s_read_result = MODBUS_BUS_OK;
    s_write_result = MODBUS_BUS_OK;
    s_raw_result = MODBUS_BUS_OK;
    s_read_calls = 0U;
    s_write_calls = 0U;
    s_raw_calls = 0U;
    s_last_read_address = 0U;
    s_last_write_address = 0U;
    s_last_write_value = 0U;
    s_last_raw_function = 0U;
    s_position_low = 0U;
    s_position_high = 0U;
    s_enable = 0U;
    s_alarm = 0U;
    s_current = 0U;
    s_temperature = 0U;
    s_real_speed_raw = 0;
    s_raw_echo_position = 0;
}

bool modbus_bus_is_initialized(const struct modbus_bus *bus)
{
    return bus == &s_fake_bus;
}

int modbus_bus_read_holding(struct modbus_bus *bus, uint8_t slave_id,
                            uint16_t address, uint16_t *data, uint16_t count)
{
    (void)slave_id;
    if (bus != &s_fake_bus || data == NULL || count == 0U) {
        return MODBUS_BUS_ERR_INVALID;
    }

    ++s_read_calls;
    s_last_read_address = address;
    if (s_read_result != MODBUS_BUS_OK) return s_read_result;

    memset(data, 0, (size_t)count * sizeof(*data));
    if (address == REG_POSITION && count == 2U) {
        data[0] = s_position_low;
        data[1] = s_position_high;
    } else if (count == 1U) {
        switch (address) {
        case REG_ENABLE:
            data[0] = s_enable;
            break;
        case REG_ALARM:
            data[0] = s_alarm;
            break;
        case REG_CURRENT:
            data[0] = s_current;
            break;
        case REG_REAL_SPEED:
            data[0] = (uint16_t)s_real_speed_raw;
            break;
        case REG_TEMPERATURE:
            data[0] = s_temperature;
            break;
        default:
            data[0] = 0U;
            break;
        }
    }
    return MODBUS_BUS_OK;
}

int modbus_bus_write_register(struct modbus_bus *bus, uint8_t slave_id,
                              uint16_t address, uint16_t value)
{
    (void)slave_id;
    if (bus != &s_fake_bus) return MODBUS_BUS_ERR_INVALID;
    ++s_write_calls;
    s_last_write_address = address;
    s_last_write_value = value;
    return s_write_result;
}

int modbus_bus_raw_transaction(struct modbus_bus *bus,
                               struct modbus_raw_request *request)
{
    uint32_t raw;

    if (bus != &s_fake_bus || request == NULL || request->response_data == NULL ||
        request->response_capacity < 8U) {
        return MODBUS_BUS_ERR_INVALID;
    }

    ++s_raw_calls;
    s_last_raw_function = request->function_code;
    if (s_raw_result != MODBUS_BUS_OK) return s_raw_result;

    raw = (uint32_t)s_raw_echo_position;
    request->response_data[0] = request->slave_id;
    request->response_data[1] = request->function_code;
    request->response_data[2] = (uint8_t)(raw >> 8);
    request->response_data[3] = (uint8_t)raw;
    request->response_data[4] = (uint8_t)(raw >> 24);
    request->response_data[5] = (uint8_t)(raw >> 16);
    request->response_data[6] = 0U;
    request->response_data[7] = 0U;
    request->response_length = 8U;
    return MODBUS_BUS_OK;
}

static int start_era(struct motor_era *motor)
{
    static const struct motor_modbus_endpoint endpoint = {
        .bus = &s_fake_bus,
        .slave_id = 3U
    };
    int ret = motor_era_init(motor, "era-test", &endpoint);
    return ret == MOTOR_OK ? motor_init(&motor->base) : ret;
}

static int finish_era(struct motor_era *motor)
{
    return motor_deinit(&motor->base);
}

static int test_stop_success_and_speed_cache_separation(void)
{
    struct motor_era motor = {0};
    int32_t actual_velocity = 0;

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_era(&motor) == MOTOR_OK);

    s_real_speed_raw = 1234;
    CHECK(motor_get_velocity(&motor.base, &actual_velocity) == MOTOR_OK);
    CHECK(actual_velocity == 123);
    CHECK(motor.cached_actual_velocity == 123);
    CHECK((motor.cache_valid_fields & MOTOR_ERA_CACHE_VALID_ACTUAL_VELOCITY) != 0U);

    CHECK(motor_set_velocity(&motor.base, 120) == MOTOR_OK);
    CHECK(s_last_write_address == REG_TARGET_SPEED);
    CHECK(s_last_write_value == 120U);
    CHECK(motor.cached_target_velocity == 120);
    CHECK((motor.cache_valid_fields & MOTOR_ERA_CACHE_VALID_TARGET_VELOCITY) != 0U);

    CHECK(motor_stop(&motor.base) == MOTOR_OK);
    CHECK(s_last_write_address == REG_TARGET_SPEED);
    CHECK(s_last_write_value == 0U);
    CHECK(motor.cached_target_velocity == 0);
    CHECK(motor.cached_actual_velocity == 123);
    CHECK(motor.base.motion_requested == false);
    CHECK(motor_has_capability(&motor.base, MOTOR_CAP_STOP));
    CHECK(finish_era(&motor) == MOTOR_OK);
    return 0;
}

static int test_stop_failure_does_not_update_state(void)
{
    struct motor_era motor = {0};

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_era(&motor) == MOTOR_OK);
    CHECK(motor_set_velocity(&motor.base, 120) == MOTOR_OK);
    motor.base.motion_requested = true;

    s_write_result = MODBUS_BUS_ERR_BUSY;
    CHECK(motor_stop(&motor.base) == MOTOR_ERR_BUSY);
    CHECK(motor.cached_target_velocity == 120);
    CHECK(motor.base.motion_requested == true);
    CHECK(finish_era(&motor) == MOTOR_OK);
    return 0;
}

static int test_zero_actual_speed_is_not_target_reached(void)
{
    struct motor_era motor = {0};
    struct motor_status status;

    fake_freertos_reset();
    fake_bus_reset();
    s_enable = 1U;
    s_real_speed_raw = 0;
    CHECK(start_era(&motor) == MOTOR_OK);
    memset(&status, 0, sizeof(status));
    CHECK(motor_get_status(&motor.base, &status) == MOTOR_OK);
    CHECK((status.state_flags & MOTOR_STATE_ENABLED) != 0U);
    CHECK((status.state_flags & MOTOR_STATE_RUNNING) == 0U);
    CHECK((status.state_flags & MOTOR_STATE_BUSY) == 0U);
    CHECK((status.state_flags & MOTOR_STATE_TARGET_REACHED) == 0U);
    CHECK((status.valid_fields & MOTOR_STATUS_VALID_VELOCITY) != 0U);
    CHECK(motor.cached_actual_velocity == 0);
    CHECK((motor.cache_valid_fields & MOTOR_ERA_CACHE_VALID_ACTUAL_VELOCITY) != 0U);
    CHECK(finish_era(&motor) == MOTOR_OK);
    return 0;
}

static int test_custom_position_response_only_confirms_transaction(void)
{
    struct motor_era motor = {0};
    int64_t position = 0;
    int32_t parsed = 0;
    uint8_t response[8] = {3U, 0x78U, 0x33U, 0x44U, 0x11U, 0x22U, 0U, 0U};

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_era(&motor) == MOTOR_OK);

    motor.cached_position = 100;
    motor.cache_valid_fields = MOTOR_ERA_CACHE_VALID_POSITION;
    s_raw_echo_position = 0x11223344;
    CHECK(motor_move_relative(&motor.base, 50) == MOTOR_OK);
    CHECK(s_last_raw_function == 0x78U);
    CHECK(motor.cached_position == 100);
    CHECK((motor.cache_valid_fields & MOTOR_ERA_CACHE_VALID_POSITION) != 0U);

    s_raw_echo_position = (int32_t)0x55667788U;
    CHECK(motor_move_absolute(&motor.base, 200) == MOTOR_OK);
    CHECK(s_last_raw_function == 0x7BU);
    CHECK(motor.cached_position == 100);

    CHECK(motor_era_protocol_validate_position_response(0x78U, response, 8U) == MOTOR_OK);
    CHECK(motor_era_protocol_parse_position_response(0x78U, response, 8U, &parsed) == MOTOR_OK);
    CHECK((uint32_t)parsed == UINT32_C(0x11223344));
    CHECK(motor_era_protocol_validate_position_response(0x78U, response, 7U) == MOTOR_ERR_PROTOCOL);
    CHECK(motor_era_protocol_validate_position_response(0x7BU, response, 8U) == MOTOR_ERR_PROTOCOL);
    CHECK(finish_era(&motor) == MOTOR_OK);
    return 0;
}

static int test_position_feedback_comes_from_0x16_0x17(void)
{
    struct motor_era motor = {0};
    int64_t position = 0;

    fake_freertos_reset();
    fake_bus_reset();
    s_position_low = 0x7788U;
    s_position_high = 0x5566U;
    CHECK(start_era(&motor) == MOTOR_OK);
    CHECK(motor_get_position(&motor.base, &position) == MOTOR_OK);
    CHECK(position == INT64_C(0x55667788));
    CHECK(s_last_read_address == REG_POSITION);
    CHECK(motor.cached_position == (int32_t)0x55667788U);
    CHECK((motor.cache_valid_fields & MOTOR_ERA_CACHE_VALID_POSITION) != 0U);
    CHECK(finish_era(&motor) == MOTOR_OK);
    return 0;
}

static int test_custom_transaction_busy_maps_to_motor_busy(void)
{
    struct motor_era motor = {0};

    fake_freertos_reset();
    fake_bus_reset();
    CHECK(start_era(&motor) == MOTOR_OK);
    motor.cached_position = 321;
    motor.cache_valid_fields = MOTOR_ERA_CACHE_VALID_POSITION;
    s_raw_result = MODBUS_BUS_ERR_BUSY;
    CHECK(motor_move_relative(&motor.base, 10) == MOTOR_ERR_BUSY);
    CHECK(motor.cached_position == 321);
    CHECK((motor.cache_valid_fields & MOTOR_ERA_CACHE_VALID_POSITION) != 0U);
    CHECK(finish_era(&motor) == MOTOR_OK);
    return 0;
}

int main(void)
{
    CHECK(test_stop_success_and_speed_cache_separation() == 0);
    CHECK(test_stop_failure_does_not_update_state() == 0);
    CHECK(test_zero_actual_speed_is_not_target_reached() == 0);
    CHECK(test_custom_position_response_only_confirms_transaction() == 0);
    CHECK(test_position_feedback_comes_from_0x16_0x17() == 0);
    CHECK(test_custom_transaction_busy_maps_to_motor_busy() == 0);
    puts("motor era host tests passed");
    return 0;
}
