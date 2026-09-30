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

void board_test_reset(void)
{
    board_test_fail_name = NULL;
    memset(board_test_cleanup_order, 0, sizeof(board_test_cleanup_order));
    board_test_cleanup_count = 0U;
    board_test_bus_deinit_count = 0U;
    board_test_rs485_deinit_count = 0U;
    board_test_rs485_init_result = BSP_RS485_OK;
    board_test_modbus_init_result = MODBUS_BUS_OK;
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
