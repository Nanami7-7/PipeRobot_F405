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
extern char board_test_cleanup_order[5][24];
extern unsigned board_test_cleanup_count;
extern unsigned board_test_bus_deinit_count;
extern unsigned board_test_rs485_deinit_count;
extern int board_test_rs485_init_result;
extern int board_test_modbus_init_result;
void board_test_reset(void);
/* P2-7 探测替身状态（审核补充用例需要直接观测/设置） */
extern int board_test_read_holding_result;
extern uint32_t board_test_read_holding_count;
extern uint8_t board_test_slave_online[4];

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
    CHECK(board_test_bus_deinit_count == 0U);
    CHECK(board_test_rs485_deinit_count == 0U);

    /* 半初始化状态不能被重复 init 覆盖，必须先停机释放。 */
    CHECK(motors_board_init() == MOTOR_ERR_BUSY);
    CHECK(board_test_bus_deinit_count == 0U);
    CHECK(board_test_rs485_deinit_count == 0U);

    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == expected_count);
    for (i = 0U; i < expected_count; ++i) {
        CHECK(strcmp(board_test_cleanup_order[i], expected[i]) == 0);
    }
    CHECK(board_test_bus_deinit_count == 1U);
    CHECK(board_test_rs485_deinit_count == 1U);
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
    CHECK(board_test_cleanup_count == 1U);
    CHECK(strcmp(board_test_cleanup_order[0], "rs485") == 0);
    CHECK(board_test_bus_deinit_count == 0U);
    CHECK(board_test_rs485_deinit_count == 1U);

    board_test_reset();
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 != NULL &&
          g_motor_era != NULL);
    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(board_test_cleanup_count == 5U);
    CHECK(board_test_bus_deinit_count == 1U);
    CHECK(board_test_rs485_deinit_count == 1U);
    CHECK(strcmp(board_test_cleanup_order[3], "bus") == 0);
    CHECK(strcmp(board_test_cleanup_order[4], "rs485") == 0);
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
    CHECK(board_test_cleanup_count == 1U);
    CHECK(strcmp(board_test_cleanup_order[0], "rs485") == 0);
    CHECK(board_test_bus_deinit_count == 0U);
    CHECK(board_test_rs485_deinit_count == 1U);
    return 0;
}

/* 审核补充用例 T4：探测收到 Modbus 异常响应（ERR_DEVICE）时，仍应判定"从站在线"，
 * 即不进入"无电机快速跳过"分支。判据：探测在 1 号从站即停止 + 轴句柄被正常创建。 */
static int verify_probe_exception_means_present(void)
{
    board_test_reset();
    fake_freertos_reset();
    board_test_read_holding_result = MODBUS_BUS_ERR_DEVICE;   /* 从站以异常响应拒绝该地址 */

    CHECK(motors_board_init() == MOTOR_OK);
    /* 异常响应 ⇒ 视为在线 ⇒ 在 1 号从站即 break，不会继续探测 2/3 号 */
    CHECK(board_test_read_holding_count == 1U);
    /* 未走快速跳过分支 ⇒ 三个轴句柄应已被创建 */
    CHECK(g_motor_stepper_1 != NULL);
    CHECK(g_motor_stepper_2 != NULL);
    CHECK(g_motor_era != NULL);
    CHECK(motors_board_deinit() == MOTOR_OK);
    return 0;
}

/* 审核补充用例 T3：board_test_reset() 必须复位新增替身状态，避免用例间状态泄漏。 */
static int verify_test_double_reset(void)
{
    board_test_read_holding_result = MODBUS_BUS_ERR_TIMEOUT;
    board_test_read_holding_count = 42U;
    board_test_slave_online[1] = 0U;
    board_test_slave_online[2] = 0U;
    board_test_slave_online[3] = 0U;
    board_test_reset();
    CHECK(board_test_read_holding_result == MODBUS_BUS_OK);
    CHECK(board_test_read_holding_count == 0U);
    CHECK(board_test_slave_online[1] == 1U &&
          board_test_slave_online[2] == 1U &&
          board_test_slave_online[3] == 1U);
    return 0;
}

static int verify_axis_bus_failure(void)
{
    board_test_reset();
    fake_freertos_reset();
    board_test_modbus_init_result = MODBUS_BUS_ERR_IO;

    CHECK(motors_board_init_axis(1U) == MOTOR_ERR_IO);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_read_holding_count == 0U);
    CHECK(board_test_bus_deinit_count == 0U);
    CHECK(board_test_rs485_deinit_count == 1U);

    board_test_reset();
    fake_freertos_reset();
    board_test_read_holding_result = MODBUS_BUS_ERR_BUSY;
    CHECK(motors_board_init_axis(1U) == MOTOR_ERR_BUSY);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_read_holding_count == 1U);
    CHECK(motors_board_deinit() == MOTOR_OK);
    return 0;
}

static int verify_axis_retry_and_idempotence(void)
{
    struct motor_base *axis_2;

    board_test_reset();
    fake_freertos_reset();
    board_test_slave_online[1] = 0U;
    board_test_slave_online[2] = 0U;
    board_test_slave_online[3] = 0U;

    CHECK(motors_board_init_axis(1U) == MOTOR_OK);
    CHECK(motors_board_init_axis(2U) == MOTOR_OK);
    CHECK(motors_board_init_axis(3U) == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    /* Offline slaves time out; the probe retries once per attempt, so
     * each absent slave costs two reads. */
    CHECK(board_test_read_holding_count == 6U);

    board_test_slave_online[2] = 1U;
    CHECK(motors_board_init_axis(2U) == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 != NULL &&
          g_motor_era == NULL);
    axis_2 = g_motor_stepper_2;
    /* The successful probe answers on the first read (no retry). */
    CHECK(board_test_read_holding_count == 7U);

    CHECK(motors_board_init_axis(2U) == MOTOR_OK);
    CHECK(g_motor_stepper_2 == axis_2);
    /* The successful probe answers on the first read (no retry). */
    CHECK(board_test_read_holding_count == 7U);
    CHECK(board_test_cleanup_count == 0U);

    board_test_slave_online[1] = 1U;
    CHECK(motors_board_init_axis(1U) == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 == axis_2);
    board_test_slave_online[3] = 1U;
    CHECK(motors_board_init_axis(3U) == MOTOR_OK);
    CHECK(g_motor_era != NULL && g_motor_stepper_2 == axis_2);
    CHECK(motors_board_deinit() == MOTOR_OK);
    return 0;
}

static int verify_axis_failure_isolated_and_retryable(void)
{
    struct motor_base *axis_1;
    struct motor_base *axis_3;

    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = "stepper-2";

    CHECK(motors_board_init_axis(1U) == MOTOR_OK);
    axis_1 = g_motor_stepper_1;
    CHECK(axis_1 != NULL);
    CHECK(motors_board_init_axis(2U) == MOTOR_ERR_DEVICE);
    CHECK(g_motor_stepper_2 == NULL);
    CHECK(g_motor_stepper_1 == axis_1);
    CHECK(motors_board_init_axis(3U) == MOTOR_OK);
    axis_3 = g_motor_era;
    CHECK(axis_3 != NULL && g_motor_stepper_1 == axis_1);

    board_test_fail_name = NULL;
    CHECK(motors_board_init_axis(2U) == MOTOR_OK);
    CHECK(g_motor_stepper_2 != NULL);
    CHECK(g_motor_stepper_1 == axis_1 && g_motor_era == axis_3);
    CHECK(motors_board_deinit() == MOTOR_OK);
    return 0;
}

static int verify_invalid_axis(void)
{
    board_test_reset();
    fake_freertos_reset();
    CHECK(motors_board_init_axis(0U) == MOTOR_ERR_INVALID);
    CHECK(motors_board_init_axis(4U) == MOTOR_ERR_INVALID);
    CHECK(board_test_read_holding_count == 0U);
    CHECK(board_test_rs485_deinit_count == 0U);
    return 0;
}

int main(void)
{
    const char *fail_stepper_1[] = {
        "stepper-1", "era-motor", "stepper-2", "bus", "rs485"
    };
    const char *fail_stepper_2[] = {
        "stepper-2", "era-motor", "stepper-1", "bus", "rs485"
    };
    const char *fail_era[] = {
        "era-motor", "stepper-2", "stepper-1", "bus", "rs485"
    };

    CHECK(verify_rs485_failure() == 0);
    CHECK(verify_bus_failure() == 0);
    CHECK(verify_partial_failure("stepper-1", 1U,
                                 fail_stepper_1, 5U) == 0);
    CHECK(verify_partial_failure("stepper-2", 2U,
                                 fail_stepper_2, 5U) == 0);
    CHECK(verify_partial_failure("era-motor", 3U,
                                 fail_era, 5U) == 0);

    board_test_reset();
    fake_freertos_reset();
    board_test_fail_name = NULL;
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 != NULL &&
          g_motor_era != NULL);
    CHECK(motors_board_init() == MOTOR_OK); /* 已完整发布时保持幂等。 */
    CHECK(board_test_cleanup_count == 0U);
    CHECK(board_test_bus_deinit_count == 0U);
    CHECK(board_test_rs485_deinit_count == 0U);
    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == 5U);
    CHECK(strcmp(board_test_cleanup_order[0], "era-motor") == 0);
    CHECK(strcmp(board_test_cleanup_order[1], "stepper-2") == 0);
    CHECK(strcmp(board_test_cleanup_order[2], "stepper-1") == 0);
    CHECK(strcmp(board_test_cleanup_order[3], "bus") == 0);
    CHECK(strcmp(board_test_cleanup_order[4], "rs485") == 0);
    CHECK(board_test_bus_deinit_count == 1U);
    CHECK(board_test_rs485_deinit_count == 1U);

    /* 正常停机后必须能够重新构造并重新发布全部轴。 */
    board_test_reset();
    fake_freertos_reset();
    CHECK(motors_board_init() == MOTOR_OK);
    CHECK(g_motor_stepper_1 != NULL && g_motor_stepper_2 != NULL &&
          g_motor_era != NULL);
    CHECK(motors_board_deinit() == MOTOR_OK);
    CHECK(g_motor_stepper_1 == NULL && g_motor_stepper_2 == NULL &&
          g_motor_era == NULL);
    CHECK(board_test_cleanup_count == 5U);
    CHECK(board_test_bus_deinit_count == 1U);
    CHECK(board_test_rs485_deinit_count == 1U);
    CHECK(strcmp(board_test_cleanup_order[3], "bus") == 0);
    CHECK(strcmp(board_test_cleanup_order[4], "rs485") == 0);
    /* 审核补充用例 */
    CHECK(verify_probe_exception_means_present() == 0);
    CHECK(verify_test_double_reset() == 0);
    CHECK(verify_axis_bus_failure() == 0);
    CHECK(verify_axis_retry_and_idempotence() == 0);
    CHECK(verify_axis_failure_isolated_and_retryable() == 0);
    CHECK(verify_invalid_axis() == 0);

    puts("board partial initialization host tests passed");
    return 0;
}
