#include <stdio.h>
#include <string.h>
#include "motors.h"
#include "test_support.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
    return 1; } } while (0)

extern const char *board_test_fail_name;
extern char board_test_cleanup_order[3][24];
extern unsigned board_test_cleanup_count;
extern unsigned board_test_bus_deinit_count;
void board_test_reset(void);

static int verify_failure_rollback(const char *failed_name,
                                   const char *const *expected,
                                   unsigned expected_count)
{
    unsigned i;
    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = failed_name;
    CHECK(motors_board_init() == MOTOR_ERR_DEVICE);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL && g_motor_era == NULL);
    CHECK(board_test_cleanup_count == expected_count);
    for (i = 0U; i < expected_count; ++i) {
        CHECK(strcmp(board_test_cleanup_order[i], expected[i]) == 0);
    }
    CHECK(board_test_bus_deinit_count == 1U);
    CHECK(motors_board_deinit() == MOTOR_OK);
    return 0;
}

int main(void)
{
    const char *fail_stepper_1[] = {"stepper-1"};
    const char *fail_stepper_2[] = {"stepper-2", "stepper-1"};
    const char *fail_era[] = {"era-motor", "stepper-2", "stepper-1"};

    CHECK(verify_failure_rollback("stepper-1", fail_stepper_1, 1U) == 0);
    CHECK(verify_failure_rollback("stepper-2", fail_stepper_2, 2U) == 0);
    CHECK(verify_failure_rollback("era-motor", fail_era, 3U) == 0);

    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = NULL;
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 != NULL && g_motor_era != NULL);
    CHECK(motors_board_init() == MOTOR_OK); /* 已完整发布时保持幂等。 */
    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL && g_motor_era == NULL);
    CHECK(board_test_cleanup_count == 3U);
    CHECK(strcmp(board_test_cleanup_order[0], "era-motor") == 0);
    CHECK(strcmp(board_test_cleanup_order[1], "stepper-2") == 0);
    CHECK(strcmp(board_test_cleanup_order[2], "stepper-1") == 0);
    puts("board rollback host tests passed");
    return 0;
}
