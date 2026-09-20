#include "motors.h"

#include <stdbool.h>
#include "bsp_rs485_conf.h"
#include "modbus_bus.h"
#include "motor_era.h"
#include "motor_stepper.h"

#define MOTOR_STEPPER_1_SLAVE_ID ((uint8_t)1U)
#define MOTOR_STEPPER_2_SLAVE_ID ((uint8_t)2U)
#define MOTOR_ERA_SLAVE_ID       ((uint8_t)3U)

static struct modbus_bus s_modbus_bus;
static struct motor_stepper s_motor_stepper_1;
static struct motor_stepper s_motor_stepper_2;
static struct motor_era s_motor_era;
static bool s_bus_initialized;
static bool s_stepper_1_initialized;
static bool s_stepper_2_initialized;
static bool s_era_initialized;

struct motor_base *g_motor_stepper_1;
struct motor_base *g_motor_stepper_2;
struct motor_base *g_motor_era;

static struct motor_board_config s_stepper_1_config = {
    .name = "stepper-1", .slave_id = MOTOR_STEPPER_1_SLAVE_ID, .bus = &s_modbus_bus
};
static struct motor_board_config s_stepper_2_config = {
    .name = "stepper-2", .slave_id = MOTOR_STEPPER_2_SLAVE_ID, .bus = &s_modbus_bus
};
static struct motor_board_config s_era_config = {
    .name = "era-motor", .slave_id = MOTOR_ERA_SLAVE_ID, .bus = &s_modbus_bus
};

static void motors_unpublish(void)
{
    g_motor_stepper_1 = NULL;
    g_motor_stepper_2 = NULL;
    g_motor_era = NULL;
}
static void motors_cleanup(void)
{
    motors_unpublish();
    if (s_era_initialized) { (void)motor_deinit(&s_motor_era.base); s_era_initialized = false; }
    if (s_stepper_2_initialized) { (void)motor_deinit(&s_motor_stepper_2.base); s_stepper_2_initialized = false; }
    if (s_stepper_1_initialized) { (void)motor_deinit(&s_motor_stepper_1.base); s_stepper_1_initialized = false; }
    if (s_bus_initialized) { (void)modbus_bus_deinit(&s_modbus_bus); s_bus_initialized = false; }
}
static int motors_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    if (ret == MODBUS_BUS_ERR_PROTOCOL) return MOTOR_ERR_PROTOCOL;
    if (ret == MODBUS_BUS_ERR_DEVICE) return MOTOR_ERR_DEVICE;
    return MOTOR_ERR_IO;
}
int motors_board_init(void)
{
    int ret;
    if (g_motor_stepper_1 != NULL || g_motor_stepper_2 != NULL || g_motor_era != NULL) return MOTOR_OK;
    motors_unpublish();
    /* 三个从站共用 UART3/RS485；所有设备必须预先配置为同一波特率和帧格式。 */
    ret = modbus_bus_init(&s_modbus_bus, BSP_RS485_DEVICE_NAME,
                          (int)BSP_RS485_MODBUS_BAUD, BSP_RS485_MODBUS_PARITY,
                          BSP_RS485_MODBUS_DATA_BITS, BSP_RS485_MODBUS_STOP_BITS);
    if (ret != MODBUS_BUS_OK) { motors_cleanup(); return motors_map_bus_error(ret); }
    s_bus_initialized = true;
    ret = motor_stepper_init(&s_motor_stepper_1, s_stepper_1_config.name,
                             s_stepper_1_config.bus, s_stepper_1_config.slave_id);
    if (ret != MOTOR_OK) { motors_cleanup(); return ret; }
    ret = motor_init(&s_motor_stepper_1.base);
    if (ret != MOTOR_OK) { motors_cleanup(); return ret; }
    s_stepper_1_initialized = true;
    ret = motor_stepper_init(&s_motor_stepper_2, s_stepper_2_config.name,
                             s_stepper_2_config.bus, s_stepper_2_config.slave_id);
    if (ret != MOTOR_OK) { motors_cleanup(); return ret; }
    ret = motor_init(&s_motor_stepper_2.base);
    if (ret != MOTOR_OK) { motors_cleanup(); return ret; }
    s_stepper_2_initialized = true;
    ret = motor_era_init(&s_motor_era, s_era_config.name,
                         s_era_config.bus, s_era_config.slave_id);
    if (ret != MOTOR_OK) { motors_cleanup(); return ret; }
    ret = motor_init(&s_motor_era.base);
    if (ret != MOTOR_OK) { motors_cleanup(); return ret; }
    s_era_initialized = true;
    /* 只有三个设备和共享总线都成功后才发布基类句柄。 */
    g_motor_stepper_1 = &s_motor_stepper_1.base;
    g_motor_stepper_2 = &s_motor_stepper_2.base;
    g_motor_era = &s_motor_era.base;
    return MOTOR_OK;
}
int motors_board_deinit(void)
{
    motors_cleanup();
    return MOTOR_OK;
}
