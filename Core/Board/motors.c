/**
 * @file    motors.c
 * @brief   板级 Modbus 电机实例初始化和回滚处理。
 *
 * 两个步进电机和一个时代电机共享同一个 UART3/RS485 总线对象。
 * 只有全部设备初始化成功后才发布全局基类句柄，避免上层看到半初始化对象。
 */
#include "motors.h"

#include <stdbool.h>
#include "bsp_rs485.h"
#include "bsp_rs485_conf.h"
#include "modbus_bus.h"
#include "motor_era.h"
#include "motor_stepper.h"

#define MOTOR_STEPPER_1_SLAVE_ID ((uint8_t)1U) /* 变径。 */
#define MOTOR_STEPPER_2_SLAVE_ID ((uint8_t)2U) /* 转台旋转。 */
#define MOTOR_ERA_SLAVE_ID       ((uint8_t)3U) /* 打磨角度调整。 */

static struct modbus_bus s_modbus_bus;
static struct motor_stepper s_motor_stepper_1;
static struct motor_stepper s_motor_stepper_2;
static struct motor_era s_motor_era;
static bool s_bus_initialized;
/* 标记对象已构造，而非仅表示驱动已启动；构造后启动失败也必须回滚。 */
static bool s_stepper_1_constructed;
static bool s_stepper_2_constructed;
static bool s_era_constructed;

struct motor_base *g_motor_stepper_1;
struct motor_base *g_motor_stepper_2;
struct motor_base *g_motor_era;

#define MOTOR_STEPPER_COMMON_FEATURES \
    (MOTOR_STEPPER_FEATURE_SYSTEM | MOTOR_STEPPER_FEATURE_BASIC | \
     MOTOR_STEPPER_FEATURE_SAFETY | MOTOR_STEPPER_FEATURE_GPIO | \
     MOTOR_STEPPER_FEATURE_PROFILE | MOTOR_STEPPER_FEATURE_ANALOG | \
     MOTOR_STEPPER_FEATURE_SYNC | MOTOR_STEPPER_FEATURE_LIMIT | \
     MOTOR_STEPPER_FEATURE_HOME | MOTOR_STEPPER_FEATURE_OFFLINE)

static const struct motor_board_config s_stepper_1_config = {
    .name = "stepper-1",
    .endpoint = { .bus = &s_modbus_bus, .slave_id = MOTOR_STEPPER_1_SLAVE_ID },
    .stepper_config = {
        .control_mode = MOTOR_STEPPER_CONTROL_OPEN_LOOP,
        .feedback_type = MOTOR_STEPPER_FEEDBACK_NONE,
        /* 只记录期望初始模式；启动时读取真实 0x6007，不强制覆盖设备。 */
        .default_mode = MOTOR_STEPPER_MODE_POSITION,
        .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
        .feature_mask = MOTOR_STEPPER_COMMON_FEATURES
    }
};
static const struct motor_board_config s_stepper_2_config = {
    .name = "stepper-2",
    .endpoint = { .bus = &s_modbus_bus, .slave_id = MOTOR_STEPPER_2_SLAVE_ID },
    .stepper_config = {
        .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
        /* 暂按现有资料配置为增量式反馈，待实机确认；不是自动识别结果。 */
        .feedback_type = MOTOR_STEPPER_FEEDBACK_INCREMENTAL,
        .default_mode = MOTOR_STEPPER_MODE_POSITION,
        .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
        .feature_mask = MOTOR_STEPPER_COMMON_FEATURES | MOTOR_STEPPER_FEATURE_CLOSED_LOOP
    }
};
static const struct motor_board_config s_era_config = {
    .name = "era-motor", .endpoint = { .bus = &s_modbus_bus, .slave_id = MOTOR_ERA_SLAVE_ID }
};

static int motors_map_bus_error(int ret);

/* 先撤销发布，再执行清理，确保失败回滚期间上层不会拿到悬空句柄。 */
static void motors_unpublish(void)
{
    g_motor_stepper_1 = NULL;
    g_motor_stepper_2 = NULL;
    g_motor_era = NULL;
}

/*
 * 按构造顺序的逆序释放设备和共享总线。某个对象释放失败时保留其标志，
 * 且绝不释放仍被对象引用的共享总线，后续可在停机后重试清理。
 */
static int motors_cleanup(void)
{
    int first_error = MOTOR_OK;
    int ret;

    motors_unpublish();
    if (s_era_constructed) {
        ret = motor_deinit(&s_motor_era.base);
        if (ret == MOTOR_OK) s_era_constructed = false;
        else if (first_error == MOTOR_OK) first_error = ret;
    }
    if (s_stepper_2_constructed) {
        ret = motor_deinit(&s_motor_stepper_2.base);
        if (ret == MOTOR_OK) s_stepper_2_constructed = false;
        else if (first_error == MOTOR_OK) first_error = ret;
    }
    if (s_stepper_1_constructed) {
        ret = motor_deinit(&s_motor_stepper_1.base);
        if (ret == MOTOR_OK) s_stepper_1_constructed = false;
        else if (first_error == MOTOR_OK) first_error = ret;
    }

    if (s_bus_initialized && !s_era_constructed &&
        !s_stepper_2_constructed && !s_stepper_1_constructed) {
        ret = modbus_bus_deinit(&s_modbus_bus);
        if (ret == MODBUS_BUS_OK) s_bus_initialized = false;
        else if (first_error == MOTOR_OK) first_error = motors_map_bus_error(ret);
    }
    return first_error;
}

static int motors_rollback(int original_error)
{
    int cleanup_error = motors_cleanup();
    return cleanup_error != MOTOR_OK ? cleanup_error : original_error;
}

/* Board 层把总线错误转换为对外统一的电机错误码。 */
static int motors_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_BUSY) return MOTOR_ERR_BUSY;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    if (ret == MODBUS_BUS_ERR_PROTOCOL) return MOTOR_ERR_PROTOCOL;
    if (ret == MODBUS_BUS_ERR_DEVICE) return MOTOR_ERR_DEVICE;
    return MOTOR_ERR_IO;
}
/* 初始化顺序为共享总线、两个步进电机、时代电机，全部成功后再发布句柄。 */
int motors_board_init(void)
{
    int ret;
    bool any_published = g_motor_stepper_1 != NULL ||
                         g_motor_stepper_2 != NULL || g_motor_era != NULL;
    bool fully_published = g_motor_stepper_1 == &s_motor_stepper_1.base &&
                           g_motor_stepper_2 == &s_motor_stepper_2.base &&
                           g_motor_era == &s_motor_era.base &&
                           s_bus_initialized && s_stepper_1_constructed &&
                           s_stepper_2_constructed && s_era_constructed;

    if (fully_published) {
        return MOTOR_OK;
    }
    /* 不覆盖仍存活的内部对象，也不把半发布状态伪装成一次新初始化。 */
    if (any_published || s_bus_initialized || s_stepper_1_constructed ||
        s_stepper_2_constructed || s_era_constructed) {
        return MOTOR_ERR_BUSY;
    }

    /*
     * Board 层统一拥有 RS485/Modbus 初始化权，避免 FreeRTOS 和 Board
     * 分别初始化同一个 UART。BSP 会真实校验并配置 USART3 的 19200 8N1。
     */
    ret = BSP_Rs485_Init(BSP_RS485_MODBUS_BAUD, BSP_RS485_MODBUS_PARITY,
                         BSP_RS485_MODBUS_DATA_BITS,
                         BSP_RS485_MODBUS_STOP_BITS);
    if (ret != BSP_RS485_OK) {
        ret = (ret == BSP_RS485_ERR_INVALID) ? MOTOR_ERR_INVALID : MOTOR_ERR_IO;
        return motors_rollback(ret);
    }

    /* 三个从站共用 UART3/RS485；所有设备必须使用同一波特率和帧格式。 */
    ret = modbus_bus_init(&s_modbus_bus, BSP_RS485_DEVICE_NAME,
                          (int)BSP_RS485_MODBUS_BAUD, BSP_RS485_MODBUS_PARITY,
                          BSP_RS485_MODBUS_DATA_BITS, BSP_RS485_MODBUS_STOP_BITS);
    if (ret != MODBUS_BUS_OK) {
        return motors_rollback(motors_map_bus_error(ret));
    }
    s_bus_initialized = true;

    ret = motor_stepper_init(&s_motor_stepper_1, s_stepper_1_config.name,
                             &s_stepper_1_config.endpoint,
                             &s_stepper_1_config.stepper_config);
    if (ret != MOTOR_OK) return motors_rollback(ret);
    s_stepper_1_constructed = true;
    ret = motor_init(&s_motor_stepper_1.base);
    if (ret != MOTOR_OK) return motors_rollback(ret);

    ret = motor_stepper_init(&s_motor_stepper_2, s_stepper_2_config.name,
                             &s_stepper_2_config.endpoint,
                             &s_stepper_2_config.stepper_config);
    if (ret != MOTOR_OK) return motors_rollback(ret);
    s_stepper_2_constructed = true;
    ret = motor_init(&s_motor_stepper_2.base);
    if (ret != MOTOR_OK) return motors_rollback(ret);

    ret = motor_era_init(&s_motor_era, s_era_config.name,
                         &s_era_config.endpoint);
    if (ret != MOTOR_OK) return motors_rollback(ret);
    s_era_constructed = true;
    ret = motor_init(&s_motor_era.base);
    if (ret != MOTOR_OK) return motors_rollback(ret);

    /* 只有三个设备和共享总线都成功后才发布基类句柄。 */
    g_motor_stepper_1 = &s_motor_stepper_1.base;
    g_motor_stepper_2 = &s_motor_stepper_2.base;
    g_motor_era = &s_motor_era.base;
    return MOTOR_OK;
}

/*
 * 对外提供幂等的板级释放入口。调用前必须停止所有访问这些电机或总线的任务；
 * 若对象锁或驱动清理失败，资源标记会保留，调用者可在安全时重试。
 */
int motors_board_deinit(void)
{
    return motors_cleanup();
}
