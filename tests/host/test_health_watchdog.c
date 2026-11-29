#include <stdio.h>

#include "host_health_watchdog.h"

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)

static int test_feed_requires_all_components(void)
{
    struct host_health_watchdog watchdog;

    CHECK(host_health_watchdog_init(&watchdog, 100U, 50U) == 0);
    CHECK(host_health_watchdog_service(&watchdog, 101U) ==
          HOST_HEALTH_WATCHDOG_WAIT);
    CHECK(host_health_watchdog_mark_progress(
              &watchdog, HOST_HEALTH_COMPONENT_HOST_SERVICE, 102U) == 0);
    CHECK(host_health_watchdog_mark_progress(
              &watchdog, HOST_HEALTH_COMPONENT_MOTOR_TASK, 103U) == 0);
    CHECK(host_health_watchdog_service(&watchdog, 104U) ==
          HOST_HEALTH_WATCHDOG_WAIT);
    CHECK(host_health_watchdog_mark_progress(
              &watchdog, HOST_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE, 105U) == 0);
    CHECK(host_health_watchdog_service(&watchdog, 106U) ==
          HOST_HEALTH_WATCHDOG_FEED);
    CHECK(watchdog.feed_count == 1U);
    CHECK(host_health_watchdog_service(&watchdog, 107U) ==
          HOST_HEALTH_WATCHDOG_WAIT);
    return 0;
}

static int test_stalled_health_expires_and_forbids_motion_restore(void)
{
    struct host_health_watchdog watchdog;

    CHECK(host_health_watchdog_init(&watchdog, 0U, 100U) == 0);
    CHECK(host_health_watchdog_mark_progress(
              &watchdog, HOST_HEALTH_COMPONENT_HOST_SERVICE, 10U) == 0);
    CHECK(host_health_watchdog_service(&watchdog, 109U) ==
          HOST_HEALTH_WATCHDOG_WAIT);
    CHECK(host_health_watchdog_service(&watchdog, 110U) ==
          HOST_HEALTH_WATCHDOG_EXPIRED);
    CHECK(host_health_watchdog_service(&watchdog, 111U) ==
          HOST_HEALTH_WATCHDOG_EXPIRED);
    CHECK(host_health_watchdog_motion_restore_forbidden(&watchdog));
    return 0;
}

static int test_reset_cause_is_retained(void)
{
    struct host_health_watchdog watchdog;

    CHECK(host_health_watchdog_init(&watchdog, 0U, 100U) == 0);
    host_health_watchdog_set_reset_cause(&watchdog, HOST_RESET_CAUSE_IWDG);
    CHECK(host_health_watchdog_reset_cause(&watchdog) == HOST_RESET_CAUSE_IWDG);
    CHECK(host_health_watchdog_motion_restore_forbidden(&watchdog));
    return 0;
}

int main(void)
{
    CHECK(test_feed_requires_all_components() == 0);
    CHECK(test_stalled_health_expires_and_forbids_motion_restore() == 0);
    CHECK(test_reset_cause_is_retained() == 0);
    puts("health watchdog tests passed");
    return 0;
}
