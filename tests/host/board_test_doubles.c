#include <string.h>
#include "bsp_rs485.h"
#include "modbus_bus.h"
#include "motor_base.h"
#include "motor_era.h"
#include "motor_stepper.h"
#include "test_support.h"

#define BOARD_TEST_CLEANUP_CAPACITY 5U

const char *board_test_fail_name;
char board_test_cleanup_order[BOARD_TEST_CLEANUP_CAPACITY][24];
unsigned board_test_cleanup_count;
unsigned board_test_bus_deinit_count;
unsigned board_test_rs485_deinit_count;
int board_test_rs485_init_result;
int board_test_modbus_init_result;

static void board_test_record_cleanup(const char *name)
{
    if (board_test_cleanup_count < BOARD_TEST_CLEANUP_CAPACITY) {
        (void)strncpy(board_test_cleanup_order[board_test_cleanup_count],
                      name, sizeof(board_test_cleanup_order[0]) - 1U);
        board_test_cleanup_order[board_test_cleanup_count]
            [sizeof(board_test_cleanup_order[0]) - 1U] = '\0';
        board_test_cleanup_count++;
    }
}

static int board_fake_driver_init(struct motor_base *base)
{
    return board_test_fail_name != NULL && strcmp(base->name, board_test_fail_name) == 0 ?
           MOTOR_ERR_DEVICE : MOTOR_OK;
}

static int board_fake_driver_deinit(struct motor_base *base)
{
    board_test_record_cleanup(base->name);
    return MOTOR_OK;
}

static const struct motor_ops s_board_fake_ops = {
    .capability_mask = 0U,
    .init = board_fake_driver_init,
    .deinit = board_fake_driver_deinit
};

/* P2-7 替身状态（定义在文件末尾）：此处前置声明，供 board_test_reset() 重置使用。 */
extern int board_test_read_holding_result;
extern uint32_t board_test_read_holding_count;
extern uint8_t board_test_slave_online[4];

void board_test_reset(void)
{
    board_test_fail_name = NULL;
    memset(board_test_cleanup_order, 0, sizeof(board_test_cleanup_order));
    board_test_cleanup_count = 0U;
    board_test_bus_deinit_count = 0U;
    board_test_rs485_deinit_count = 0U;
    board_test_rs485_init_result = BSP_RS485_OK;
    board_test_modbus_init_result = MODBUS_BUS_OK;
    /* 审核修正：重置 P2-7 新增替身的状态，避免用例间状态泄漏。 */
    board_test_read_holding_result = MODBUS_BUS_OK;
    board_test_read_holding_count = 0U;
    memset(board_test_slave_online, 1, sizeof(board_test_slave_online));
    board_test_slave_online[0] = 0U;
}

int BSP_Rs485_Init(uint32_t baudrate, char parity, uint8_t data_bits, uint8_t stop_bits)
{
    (void)baudrate; (void)parity; (void)data_bits; (void)stop_bits;
    return board_test_rs485_init_result;
}

int BSP_Rs485_DeInit(void)
{
    board_test_rs485_deinit_count++;
    board_test_record_cleanup("rs485");
    return BSP_RS485_OK;
}

int modbus_bus_init(struct modbus_bus *bus, const char *device, int baudrate,
                    char parity, int data_bits, int stop_bits)
{
    (void)device; (void)baudrate; (void)parity; (void)data_bits; (void)stop_bits;
    if (board_test_modbus_init_result != MODBUS_BUS_OK) {
        bus->initialized = false;
        return board_test_modbus_init_result;
    }
    bus->initialized = true;
    return MODBUS_BUS_OK;
}

int modbus_bus_deinit(struct modbus_bus *bus)
{
    board_test_bus_deinit_count++;
    board_test_record_cleanup("bus");
    bus->initialized = false;
    return MODBUS_BUS_OK;
}

int motor_stepper_init(struct motor_stepper *motor, const char *name,
                       const struct motor_modbus_endpoint *endpoint,
                       const struct motor_stepper_config *config)
{
    (void)endpoint; (void)config;
    return motor_base_init(&motor->base, name, &s_board_fake_ops, NULL, NULL, NULL);
}

int motor_era_init(struct motor_era *motor, const char *name,
                   const struct motor_modbus_endpoint *endpoint)
{
    (void)endpoint;
    return motor_base_init(&motor->base, name, &s_board_fake_ops, NULL, NULL, NULL);
}

/* P2-7：motors_board_init() 的无电机快速探测会调用 modbus_bus_read_holding()。
 * 默认返回 MODBUS_BUS_OK（模拟从站有响应），使完整轴初始化继续执行，
 * 保持 test_board_rollback 原有断言语义。 */
int board_test_read_holding_result = MODBUS_BUS_OK;
uint32_t board_test_read_holding_count = 0U;
uint8_t board_test_slave_online[4] = { 0U, 1U, 1U, 1U };

int modbus_bus_read_holding(struct modbus_bus *bus, uint8_t slave_id,
                            uint16_t address, uint16_t *data, uint16_t count)
{
    (void)bus; (void)slave_id; (void)address;
    ++board_test_read_holding_count;
    if (board_test_read_holding_result != MODBUS_BUS_OK) {
        return board_test_read_holding_result;
    }
    if (slave_id >= 4U || board_test_slave_online[slave_id] == 0U) {
        return MODBUS_BUS_ERR_TIMEOUT;
    }
    if (data != NULL && count > 0U) {
        (void)memset(data, 0, (size_t)count * sizeof(uint16_t));
    }
    return MODBUS_BUS_OK;
}
