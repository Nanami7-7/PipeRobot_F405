#include <stdio.h>

#include "host_watchdog.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static int test_first_heartbeat_and_initial_gate(void)
{
    struct host_watchdog watchdog = {0};

    CHECK(host_watchdog_init(&watchdog, 100U, 500U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_get_state(&watchdog) ==
          HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT);
    CHECK(!host_watchdog_is_ready(&watchdog));
    CHECK(!host_watchdog_is_latched(&watchdog));

    /* 首次心跳前不会因为时间流逝而锁存。 */
    CHECK(host_watchdog_poll(&watchdog, 10000U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_get_state(&watchdog) ==
          HOST_WATCHDOG_STATE_WAIT_FIRST_HEARTBEAT);
    CHECK(host_watchdog_clear(&watchdog, 10000U) ==
          HOST_WATCHDOG_ERR_NOT_READY);

    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 10000U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_get_state(&watchdog) ==
          HOST_WATCHDOG_STATE_HEARTBEAT_ACTIVE);
    CHECK(host_watchdog_is_ready(&watchdog));
    CHECK(!host_watchdog_is_latched(&watchdog));
    return 0;
}

static int test_timeout_boundary_and_new_latch_event(void)
{
    struct host_watchdog watchdog = {0};

    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 100U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_poll(&watchdog, 599U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_is_ready(&watchdog));

    /* elapsed == timeout_ms 是超时边界，必须产生一次新锁存事件。 */
    CHECK(host_watchdog_poll(&watchdog, 600U) ==
          HOST_WATCHDOG_EVENT_LATCHED);
    CHECK(host_watchdog_is_latched(&watchdog));
    CHECK(!host_watchdog_is_ready(&watchdog));
    CHECK(host_watchdog_poll(&watchdog, 601U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_is_latched(&watchdog));
    return 0;
}

static int test_heartbeat_does_not_clear_latch(void)
{
    struct host_watchdog watchdog = {0};

    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 100U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_poll(&watchdog, 600U) ==
          HOST_WATCHDOG_EVENT_LATCHED);

    /* 锁存期间的普通心跳只恢复通信租约，不解除锁存。 */
    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 650U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_is_latched(&watchdog));
    CHECK(!host_watchdog_is_ready(&watchdog));
    CHECK(host_watchdog_get_state(&watchdog) ==
          HOST_WATCHDOG_STATE_WATCHDOG_LATCHED);
    return 0;
}

static int test_clear_requires_recent_heartbeat_and_recovers(void)
{
    struct host_watchdog watchdog = {0};

    CHECK(host_watchdog_init(&watchdog, 0U, 500U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 100U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_poll(&watchdog, 600U) ==
          HOST_WATCHDOG_EVENT_LATCHED);

    /* 无新租约不能清除；在精确超时边界仍然视为不近期。 */
    CHECK(host_watchdog_clear(&watchdog, 600U) ==
          HOST_WATCHDOG_ERR_NO_RECENT_HEARTBEAT);
    CHECK(host_watchdog_is_latched(&watchdog));

    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 650U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_clear(&watchdog, 1149U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_is_ready(&watchdog));
    CHECK(!host_watchdog_is_latched(&watchdog));
    return 0;
}

static int test_clear_is_idempotent(void)
{
    struct host_watchdog watchdog = {0};

    CHECK(host_watchdog_init(&watchdog, 100U, 500U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 100U) ==
          HOST_WATCHDOG_OK);
    CHECK(host_watchdog_clear(&watchdog, 101U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_clear(&watchdog, 102U) == HOST_WATCHDOG_OK);
    CHECK(host_watchdog_is_ready(&watchdog));
    CHECK(!host_watchdog_is_latched(&watchdog));
    return 0;
}

static int test_invalid_and_uninitialized_objects(void)
{
    struct host_watchdog watchdog = {0};

    CHECK(host_watchdog_init(NULL, 0U, 500U) ==
          HOST_WATCHDOG_ERR_INVALID_ARGUMENT);
    CHECK(host_watchdog_init(&watchdog, 0U, 0U) ==
          HOST_WATCHDOG_ERR_INVALID_TIMEOUT);
    CHECK(host_watchdog_poll(&watchdog, 0U) ==
          HOST_WATCHDOG_ERR_NOT_INITIALIZED);
    CHECK(host_watchdog_on_valid_heartbeat(&watchdog, 0U) ==
          HOST_WATCHDOG_ERR_NOT_INITIALIZED);
    CHECK(host_watchdog_clear(&watchdog, 0U) ==
          HOST_WATCHDOG_ERR_NOT_INITIALIZED);
    CHECK(host_watchdog_get_state(&watchdog) == HOST_WATCHDOG_STATE_INVALID);
    CHECK(!host_watchdog_is_ready(&watchdog));
    CHECK(!host_watchdog_is_latched(&watchdog));
    return 0;
}

int main(void)
{
    CHECK(test_first_heartbeat_and_initial_gate() == 0);
    CHECK(test_timeout_boundary_and_new_latch_event() == 0);
    CHECK(test_heartbeat_does_not_clear_latch() == 0);
    CHECK(test_clear_requires_recent_heartbeat_and_recovers() == 0);
    CHECK(test_clear_is_idempotent() == 0);
    CHECK(test_invalid_and_uninitialized_objects() == 0);
    puts("host watchdog tests passed");
    return 0;
}
