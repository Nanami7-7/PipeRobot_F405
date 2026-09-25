#include <stdio.h>
#include <string.h>
#include "bsp_rs485.h"
#include "modbus_bus.h"
#include "motors.h"
#include "test_support.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
    return 1; } } while (0)

extern const char *board_test_fail_name;
extern char board_test_cleanup_order[3][24];
extern unsigned board_test_cleanup_count;
extern unsigned board_test_bus_deinit_count;
extern int board_test_rs485_init_result;
extern int board_test_modbus_init_result;
void board_test_reset(void);

static int verify_partial_failure(const char *failed_name,
                                  unsigned failed_axis,
                                  const char *const *expected,
                                  unsigned expected_count)
{
    unsigned i;

    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = failed_name;

    /* 单轴失败不阻断其他轴，Board 仍成功返回以便启动主机诊断链路。 */
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK((failed_axis != 1U || g_motor_stepper_1 == NULL) &&
          (failed_axis == 1U || g_motor_stepper_1 != NULL));
    CHECK((failed_axis != 2U || g_motor_stepper_2 == NULL) &&
          (failed_axis == 2U || g_motor_stepper_2 != NULL));
    CHECK((failed_axis != 3U || g_motor_era == NULL) &&
          (failed_axis == 3U || g_motor_era != NULL));
    CHECK(board_test_cleanup_count == 1U);
    CHECK(strcmp(board_test_cleanup_order[0], failed_name) == 0);

    /* 半初始化状态不能被重复 init 覆盖，必须先停机释放。 */
    CHECK(motors_board_init() == MOTOR_ERR_BUSY);
    CHECK(board_test_bus_deinit_count == 0U);

    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == expected_count);
    for (i = 0U; i < expected_count; ++i) {
        CHECK(strcmp(board_test_cleanup_order[i], expected[i]) == 0);
    }
    CHECK(board_test_bus_deinit_count == 1U);
    return 0;
}

static int verify_bus_failure(void)
{
    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = NULL;
    board_test_modbus_init_result = MODBUS_BUS_ERR_IO;

    CHECK(motors_board_init() == MOTOR_ERR_IO);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == 0U);
    CHECK(board_test_bus_deinit_count == 0U);

    board_test_reset();
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 != NULL &&
          g_motor_era != NULL);
    CHECK(motors_board_deinit() == MOTOR_OK);
    return 0;
}

static int verify_rs485_failure(void)
{
    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = NULL;
    board_test_rs485_init_result = BSP_RS485_ERR_INVALID;

    CHECK(motors_board_init() == MOTOR_ERR_INVALID);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == 0U);
    CHECK(board_test_bus_deinit_count == 0U);
    return 0;
}

int main(void)
{
    const char *fail_stepper_1[] = {
        "stepper-1", "era-motor", "stepper-2"
    };
    const char *fail_stepper_2[] = {
        "stepper-2", "era-motor", "stepper-1"
    };
    const char *fail_era[] = {
        "era-motor", "stepper-2", "stepper-1"
    };

    CHECK(verify_rs485_failure() == 0);
    CHECK(verify_bus_failure() == 0);
    CHECK(verify_partial_failure("stepper-1", 1U,
                                 fail_stepper_1, 3U) == 0);
    CHECK(verify_partial_failure("stepper-2", 2U,
                                 fail_stepper_2, 3U) == 0);
    CHECK(verify_partial_failure("era-motor", 3U,
                                 fail_era, 3U) == 0);

    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = NULL;
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 != NULL &&
          g_motor_era != NULL);
    CHECK(motors_board_init() == MOTOR_OK); /* 已完整发布时保持幂等。 */
    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == 3U);
    CHECK(strcmp(board_test_cleanup_order[0], "era-motor") == 0);
    CHECK(strcmp(board_test_cleanup_order[1], "stepper-2") == 0);
    CHECK(strcmp(board_test_cleanup_order[2], "stepper-1") == 0);
    puts("board partial initialization host tests passed");
    return 0;
}
