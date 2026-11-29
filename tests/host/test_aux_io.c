#include <stdio.h>
#include <stdint.h>

#include "aux_io.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

struct mock_gpio_bus {
    bool level[3];
    unsigned writes[3];
    int fail_index;
    unsigned fail_count;
    bool interlock_violation;
};

static int mock_write(struct mock_gpio_bus *bus, unsigned index, bool level)
{
    bus->writes[index]++;
    if (bus->fail_index == (int)index && bus->fail_count != 0U) {
        bus->fail_count--;
        return -1;
    }

    bus->level[index] = level;
    if (bus->level[0] && bus->level[1]) {
        bus->interlock_violation = true;
    }
    return AUX_IO_OK;
}

static int mock_q0_0(void *context, bool level)
{
    return mock_write((struct mock_gpio_bus *)context, 0U, level);
}

static int mock_q0_1(void *context, bool level)
{
    return mock_write((struct mock_gpio_bus *)context, 1U, level);
}

static int mock_camera_light(void *context, bool level)
{
    return mock_write((struct mock_gpio_bus *)context, 2U, level);
}

static struct aux_io_config configured_bus(struct mock_gpio_bus *bus)
{
    struct aux_io_config config = {
        .q0_0 = {bus, mock_q0_0},
        .q0_1 = {bus, mock_q0_1},
        .camera_light = {bus, mock_camera_light}
    };
    return config;
}

static int get_status(const struct aux_io *io,
                      uint32_t now_ms,
                      struct aux_io_status *status)
{
    return aux_io_get_status(io, now_ms, status);
}

static int test_unconfigured_gpio_is_reported(void)
{
    struct aux_io io = {0};
    struct aux_io_status status;

    CHECK(aux_io_init(&io, NULL) == AUX_IO_OK);
    CHECK(get_status(&io, 0U, &status) == AUX_IO_OK);
    CHECK(status.initialized);
    CHECK(status.state == AUX_IO_STATE_STOPPED);
    CHECK(status.requested_motion == AUX_IO_MOTION_STOP);
    CHECK(status.q0_0_gpio == AUX_IO_GPIO_UNCONFIGURED);
    CHECK(status.q0_1_gpio == AUX_IO_GPIO_UNCONFIGURED);
    CHECK(status.camera_light_gpio == AUX_IO_GPIO_UNCONFIGURED);

    CHECK(aux_io_set_motion_request(&io, true, false, 0U) ==
          AUX_IO_ERR_GPIO_UNCONFIGURED);
    CHECK(get_status(&io, 0U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_STOPPED);
    CHECK(status.requested_motion == AUX_IO_MOTION_FORWARD);
    CHECK(!status.q0_0_level && !status.q0_1_level);
    CHECK(aux_io_set_camera_light(&io, true) == AUX_IO_ERR_GPIO_UNCONFIGURED);
    return 0;
}

static int test_interlock_reverse_priority_and_dead_time(void)
{
    struct mock_gpio_bus bus = {.fail_index = -1};
    struct aux_io_config config = configured_bus(&bus);
    struct aux_io io = {0};
    struct aux_io_status status;

    CHECK(aux_io_init(&io, &config) == AUX_IO_OK);
    CHECK(bus.level[0] == false && bus.level[1] == false);

    CHECK(aux_io_set_motion_request(&io, true, false, 0U) == AUX_IO_OK);
    CHECK(get_status(&io, 0U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_FORWARD);
    CHECK(status.requested_motion == AUX_IO_MOTION_FORWARD);
    CHECK(status.q0_0_level && !status.q0_1_level);

    /* Both inputs asserted: reverse is the selected direction. */
    CHECK(aux_io_set_motion_request(&io, true, true, 10U) == AUX_IO_OK);
    CHECK(get_status(&io, 10U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_DEAD_TIME);
    CHECK(status.requested_motion == AUX_IO_MOTION_REVERSE);
    CHECK(status.dead_time_remaining_ms == AUX_IO_DIRECTION_DEAD_TIME_MS);
    CHECK(!status.q0_0_level && !status.q0_1_level);
    CHECK(!bus.level[0] && !bus.level[1]);

    CHECK(aux_io_update(&io, 109U) == AUX_IO_OK);
    CHECK(get_status(&io, 109U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_DEAD_TIME);
    CHECK(status.dead_time_remaining_ms == 1U);
    CHECK(!bus.level[0] && !bus.level[1]);

    CHECK(aux_io_update(&io, 110U) == AUX_IO_OK);
    CHECK(get_status(&io, 110U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_REVERSE);
    CHECK(status.q0_0_level == false && status.q0_1_level == true);
    CHECK(!bus.level[0] && bus.level[1]);
    CHECK(!bus.interlock_violation);

    /* Stopping has no additional dead time, and the light is independent. */
    CHECK(aux_io_set_motion_request(&io, false, false, 120U) == AUX_IO_OK);
    CHECK(aux_io_set_camera_light(&io, true) == AUX_IO_OK);
    CHECK(get_status(&io, 120U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_STOPPED);
    CHECK(!status.q0_0_level && !status.q0_1_level);
    CHECK(status.camera_light_on && bus.level[2]);
    CHECK(!bus.interlock_violation);
    CHECK(aux_io_set_camera_light(&io, false) == AUX_IO_OK);
    CHECK(!bus.level[2]);

    /* Reverse priority also applies when selecting a direction from stop. */
    CHECK(aux_io_set_motion_request(&io, true, true, 200U) == AUX_IO_OK);
    CHECK(get_status(&io, 200U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_REVERSE);
    CHECK(!status.q0_0_level && status.q0_1_level);

    /* A stop request cancels a pending reversal immediately. */
    CHECK(aux_io_set_motion_request(&io, true, false, 250U) == AUX_IO_OK);
    CHECK(aux_io_set_motion_request(&io, false, false, 300U) == AUX_IO_OK);
    CHECK(get_status(&io, 300U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_STOPPED);
    CHECK(!bus.level[0] && !bus.level[1]);
    return 0;
}

static int test_callback_failure_is_public(void)
{
    struct mock_gpio_bus bus = {.fail_index = -1};
    struct aux_io_config config = configured_bus(&bus);
    struct aux_io io = {0};
    struct aux_io_status status;

    CHECK(aux_io_init(&io, &config) == AUX_IO_OK);
    bus.fail_index = 0;
    bus.fail_count = 1U;
    CHECK(aux_io_set_motion_request(&io, true, false, 0U) ==
          AUX_IO_ERR_GPIO_WRITE);
    CHECK(get_status(&io, 0U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_STOPPED);
    CHECK(status.last_error == AUX_IO_ERR_GPIO_WRITE);
    CHECK(!status.q0_0_level && !status.q0_1_level);

    bus.fail_index = -1;
    CHECK(aux_io_set_motion_request(&io, true, false, 1U) == AUX_IO_OK);
    CHECK(aux_io_set_camera_light(&io, true) == AUX_IO_OK);
    CHECK(get_status(&io, 1U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_FORWARD);
    CHECK(status.camera_light_on);
    CHECK(status.last_error == AUX_IO_OK);
    return 0;
}

static int test_wraparound_dead_time(void)
{
    struct mock_gpio_bus bus = {.fail_index = -1};
    struct aux_io_config config = configured_bus(&bus);
    struct aux_io io = {0};
    struct aux_io_status status;

    CHECK(aux_io_init(&io, &config) == AUX_IO_OK);
    CHECK(aux_io_set_motion_request(&io, true, false, UINT32_MAX - 20U) ==
          AUX_IO_OK);
    CHECK(aux_io_set_motion_request(&io, false, true, UINT32_MAX - 10U) ==
          AUX_IO_OK);
    CHECK(aux_io_update(&io, 88U) == AUX_IO_OK);
    CHECK(get_status(&io, 88U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_DEAD_TIME);
    CHECK(status.dead_time_remaining_ms == 1U);
    CHECK(aux_io_update(&io, 89U) == AUX_IO_OK);
    CHECK(get_status(&io, 89U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_REVERSE);
    return 0;
}

static int test_not_initialized_is_public(void)
{
    struct aux_io io = {0};
    struct aux_io_status status;

    CHECK(aux_io_set_motion_request(&io, false, false, 0U) ==
          AUX_IO_ERR_NOT_INITIALIZED);
    CHECK(aux_io_update(&io, 0U) == AUX_IO_ERR_NOT_INITIALIZED);
    CHECK(aux_io_set_camera_light(&io, false) == AUX_IO_ERR_NOT_INITIALIZED);
    CHECK(aux_io_get_status(&io, 0U, &status) == AUX_IO_ERR_NOT_INITIALIZED);
    return 0;
}

int main(void)
{
    CHECK(test_unconfigured_gpio_is_reported() == 0);
    CHECK(test_interlock_reverse_priority_and_dead_time() == 0);
    CHECK(test_callback_failure_is_public() == 0);
    CHECK(test_wraparound_dead_time() == 0);
    CHECK(test_not_initialized_is_public() == 0);
    puts("aux io host tests passed");
    return 0;
}



