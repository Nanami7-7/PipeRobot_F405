/**
 * @file    motors.c
 * @brief   板级 Modbus 电机实例初始化和回滚处理。
 *
 * 两个步进电机和一个时代电机共享同一个 UART3/RS485 总线对象。
 * 每个设备独立初始化；成功的设备发布全局基类句柄，失败的设备保持 NULL，
 * 这样主机链路仍可诊断并控制其他已成功初始化的轴。
 */
#include "motors.h"

#include <stdbool.h>
#include "bsp_rs485.h"
#include "bsp_rs485_conf.h"
#include "modbus_bus.h"
#include "motor_era.h"
#include "motor_stepper.h"

#define MOTOR_STEPPER_1_SLAVE_ID ((uint8_t)1U) /* KM1：张开/收回（图纸第 7 页）。 */
#define MOTOR_STEPPER_2_SLAVE_ID ((uint8_t)2U) /* KM2：转台旋转（图纸第 7 页）。 */
#define MOTOR_ERA_SLAVE_ID       ((uint8_t)3U) /* KM3：打磨角度调整（图纸第 7 页）。 */

static struct modbus_bus s_modbus_bus;
static struct motor_stepper s_motor_stepper_1;
static struct motor_stepper s_motor_stepper_2;
static struct motor_era s_motor_era;
static bool s_bus_initialized;
static bool s_rs485_initialized;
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
        /* 实测 0x6054=14（绝对值编码器闭环）、0x6036=0（闭环生效）：
         * KM1 与 KM2 同为 14 位绝对值编码器闭环版本，2026-10-22 台架确认。 */
        .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
        .feedback_type = MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN,
        /* 只记录期望初始模式；启动时读取真实 0x6007，不强制覆盖设备。 */
        .default_mode = MOTOR_STEPPER_MODE_POSITION,
        .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
        .feature_mask = MOTOR_STEPPER_COMMON_FEATURES | MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
        /* KM1 为张开/收回直线轴，速比未实测，按 1/1 记录（计数即轴单位）。
         * 机械行程实测/暂定 [25000, 100000]：小=撑开、大=收缩。 */
        .reduction_num = 1U,
        .reduction_den = 1U,
        .limit_min = 25000,
        .limit_max = 100000
    }
};
static const struct motor_board_config s_stepper_2_config = {
    .name = "stepper-2",
    .endpoint = { .bus = &s_modbus_bus, .slave_id = MOTOR_STEPPER_2_SLAVE_ID },
    .stepper_config = {
        .control_mode = MOTOR_STEPPER_CONTROL_CLOSED_LOOP,
        /* 实测 0x6054=14：14 位绝对值编码器，不是增量式（增量式为 200~4000 CPR）。 */
        .feedback_type = MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN,
        .default_mode = MOTOR_STEPPER_MODE_POSITION,
        .allowed_mode_mask = MOTOR_STEPPER_MODE_MASK_ALL,
        .feature_mask = MOTOR_STEPPER_COMMON_FEATURES | MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
        /* 2026-10-22 实测：转台转 90°（0.25 圈）编码器走 41538 计数
         * （2.5353 电机圈）→ 速比 10.14 ≈ 10:1。 */
        .reduction_num = 10U,
        .reduction_den = 1U
    }
};
static const struct motor_board_config s_era_config = {
    .name = "era-motor", .endpoint = { .bus = &s_modbus_bus, .slave_id = MOTOR_ERA_SLAVE_ID }
};

int motors_move_relative_degrees(uint8_t logical_axis, int32_t degrees)
{
    struct motor_base *motor;

    switch (logical_axis) {
    case 1U: motor = g_motor_stepper_1; break;
    case 2U: motor = g_motor_stepper_2; break;
    case 3U: motor = g_motor_era; break;
    default: return MOTOR_ERR_INVALID;
    }
    if (motor == NULL) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    return motor_move_relative_degrees(motor, degrees);
}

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

    /* RS485 必须最后释放：Modbus 总线和全部电机都不再引用 UART5。 */
    if (s_rs485_initialized && !s_bus_initialized &&
        !s_era_constructed && !s_stepper_2_constructed &&
        !s_stepper_1_constructed) {
        ret = BSP_Rs485_DeInit();
        if (ret == BSP_RS485_OK) s_rs485_initialized = false;
        else if (first_error == MOTOR_OK) first_error = MOTOR_ERR_IO;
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

static bool motors_axis_published(uint8_t logical_axis)
{
    if (logical_axis == 1U) return g_motor_stepper_1 != NULL;
    if (logical_axis == 2U) return g_motor_stepper_2 != NULL;
    return g_motor_era != NULL;
}

static bool motors_axis_constructed(uint8_t logical_axis)
{
    if (logical_axis == 1U) return s_stepper_1_constructed;
    if (logical_axis == 2U) return s_stepper_2_constructed;
    return s_era_constructed;
}

static int motors_ensure_bus(void)
{
    int ret;

    if (s_bus_initialized) return MOTOR_OK;
    if (s_rs485_initialized || s_stepper_1_constructed ||
        s_stepper_2_constructed || s_era_constructed) {
        return MOTOR_ERR_BUSY;
    }

    ret = BSP_Rs485_Init(BSP_RS485_MODBUS_BAUD, BSP_RS485_MODBUS_PARITY,
                         BSP_RS485_MODBUS_DATA_BITS,
                         BSP_RS485_MODBUS_STOP_BITS);
    if (ret != BSP_RS485_OK) {
        (void)BSP_Rs485_DeInit();
        ret = (ret == BSP_RS485_ERR_INVALID) ? MOTOR_ERR_INVALID : MOTOR_ERR_IO;
        return motors_rollback(ret);
    }
    s_rs485_initialized = true;

    ret = modbus_bus_init(&s_modbus_bus, BSP_RS485_DEVICE_NAME,
                          (int)BSP_RS485_MODBUS_BAUD, BSP_RS485_MODBUS_PARITY,
                          BSP_RS485_MODBUS_DATA_BITS, BSP_RS485_MODBUS_STOP_BITS);
    if (ret != MODBUS_BUS_OK) {
        return motors_rollback(motors_map_bus_error(ret));
    }
    s_bus_initialized = true;
    return MOTOR_OK;
}

/*
 * 探测结果保留总线错误语义：正常响应和 Modbus 异常响应都说明从站在线；
 * 超时由调用方解释为“当前离线，可稍后重试”，其它错误不能静默吞掉。
 */
static int motors_probe_slave(uint8_t slave_id)
{
    uint16_t probe = 0U;
    /* KM1/KM2 are PMC steppers: 0x6007 is their working-mode register.
     * KM3 is a YZ-AIM servo whose map is 0x00..0x19; reading 0x6007 there
     * yields a non-standard reply (libmodbus reports PROTOCOL).  Probe the
     * servo at its alarm register (0x0E) instead. */
    uint16_t reg = (slave_id == MOTOR_ERA_SLAVE_ID)
                       ? (uint16_t)0x000EU
                       : (uint16_t)0x6007U;
    int ret = modbus_bus_read_holding(&s_modbus_bus, slave_id, reg,
                                      &probe, 1U);
    if (ret == MODBUS_BUS_OK || ret == MODBUS_BUS_ERR_DEVICE) {
        return MOTOR_OK;
    }
    /* A marginal RS485 bus corrupts transactions at random.  The failed
     * attempt already idled the bus for the whole response timeout, so one
     * immediate retry usually lands a clean transaction. */
    if (ret == MODBUS_BUS_ERR_TIMEOUT || ret == MODBUS_BUS_ERR_PROTOCOL ||
        ret == MODBUS_BUS_ERR_IO) {
        ret = modbus_bus_read_holding(&s_modbus_bus, slave_id, reg,
                                      &probe, 1U);
        if (ret == MODBUS_BUS_OK || ret == MODBUS_BUS_ERR_DEVICE) {
            return MOTOR_OK;
        }
    }
    return motors_map_bus_error(ret);
}

static int motors_construct_axis(uint8_t logical_axis)
{
    int ret;

    if (motors_axis_published(logical_axis)) return MOTOR_OK;
    if (motors_axis_constructed(logical_axis)) return MOTOR_ERR_BUSY;

    if (logical_axis == 1U) {
        ret = motor_stepper_init(&s_motor_stepper_1, s_stepper_1_config.name,
                                 &s_stepper_1_config.endpoint,
                                 &s_stepper_1_config.stepper_config);
        if (ret != MOTOR_OK) return ret;
        s_stepper_1_constructed = true;
        ret = motor_init(&s_motor_stepper_1.base);
        if (ret == MOTOR_OK) {
            g_motor_stepper_1 = &s_motor_stepper_1.base;
            return MOTOR_OK;
        }
        if (motor_deinit(&s_motor_stepper_1.base) == MOTOR_OK) {
            s_stepper_1_constructed = false;
        }
        return ret;
    }

    if (logical_axis == 2U) {
        ret = motor_stepper_init(&s_motor_stepper_2, s_stepper_2_config.name,
                                 &s_stepper_2_config.endpoint,
                                 &s_stepper_2_config.stepper_config);
        if (ret != MOTOR_OK) return ret;
        s_stepper_2_constructed = true;
        ret = motor_init(&s_motor_stepper_2.base);
        if (ret == MOTOR_OK) {
            g_motor_stepper_2 = &s_motor_stepper_2.base;
            return MOTOR_OK;
        }
        if (motor_deinit(&s_motor_stepper_2.base) == MOTOR_OK) {
            s_stepper_2_constructed = false;
        }
        return ret;
    }

    ret = motor_era_init(&s_motor_era, s_era_config.name,
                         &s_era_config.endpoint);
    if (ret != MOTOR_OK) return ret;
    /* 打磨角度：实测 90° 输出走 73773 脉冲 → 减速比 36:1。 */
    s_motor_era.reduction_num = 36U;
    s_motor_era.reduction_den = 1U;
    /* 打磨角度软限位 ±90°。 */
    s_motor_era.limit_degrees = 90;
    s_era_constructed = true;
    ret = motor_init(&s_motor_era.base);
    if (ret == MOTOR_OK) {
        g_motor_era = &s_motor_era.base;
        return MOTOR_OK;
    }
    if (motor_deinit(&s_motor_era.base) == MOTOR_OK) {
        s_era_constructed = false;
    }
    return ret;
}

int motors_board_init_axis(uint8_t logical_axis)
{
    int ret;

    if (logical_axis < 1U || logical_axis > 3U) return MOTOR_ERR_INVALID;
    if (motors_axis_published(logical_axis)) return MOTOR_OK;
    if (motors_axis_constructed(logical_axis)) return MOTOR_ERR_BUSY;
    ret = motors_ensure_bus();
    if (ret != MOTOR_OK) return ret;
    ret = motors_probe_slave(logical_axis);
    if (ret == MOTOR_ERR_TIMEOUT) return MOTOR_OK;
    if (ret != MOTOR_OK) return ret;
    return motors_construct_axis(logical_axis);
}
void motors_board_debug_scan(int32_t *rc_out, uint8_t count)
{
    /* Fingerprint each slave: read one register per drive family and pack a
     * 2-bit code per register (0=timeout, 1=ok, 2=modbus exception, 3=other).
     * regs: PUSI error / PUSI mode / ERA enable / ERA alarm. */
    static const uint16_t regs[4] = {0x6000U, 0x6007U, 0x0001U, 0x000EU};
    uint16_t probe = 0U;
    uint8_t sid;
    uint8_t r;

    if (rc_out == NULL || count == 0U) {
        return;
    }
    if (motors_ensure_bus() != MOTOR_OK) {
        for (sid = 0U; sid < count; ++sid) {
            rc_out[sid] = MOTOR_ERR_IO;
        }
        return;
    }
    for (sid = 1U; sid <= count; ++sid) {
        int32_t packed = 0;

        for (r = 0U; r < 4U; ++r) {
            int rc = modbus_bus_read_holding(&s_modbus_bus, sid, regs[r],
                                             &probe, 1U);
            int32_t code = 3;

            if (rc == MODBUS_BUS_OK) {
                code = 1;
            } else if (rc == MODBUS_BUS_ERR_DEVICE) {
                code = 2;
            } else if (rc == MODBUS_BUS_ERR_TIMEOUT) {
                code = 0;
            }
            packed |= code << (2 * r);
        }
        rc_out[sid - 1U] = packed;
    }
}

void motors_board_debug_read_km(uint8_t slave, int32_t *rc_out,
                                uint32_t *val_out, uint8_t count)
{
    /* PUSI PMC006B6 map: error/state/direction/mode/speeds/accel/decel/
     * subdivision/phase current/enable/sensor type/modbus address/position. */
    static const uint16_t regs[23] = {
        0x6000U, 0x6001U, 0x6002U, 0x6007U, 0x6008U, 0x6009U, 0x600AU, 0x600BU,
        0x600CU, 0x600DU, 0x6011U, 0x6015U, 0x2028U, 0x600EU, 0x600FU,
        0x6054U, 0x6089U, 0x608AU, 0x6036U, 0x6038U, 0x605DU,
        0x6003U, 0x6004U
    };
    uint8_t i;

    if (rc_out == NULL || val_out == NULL || count == 0U) {
        return;
    }
    if (motors_ensure_bus() != MOTOR_OK) {
        for (i = 0U; i < count; ++i) {
            rc_out[i] = MOTOR_ERR_IO;
            val_out[i] = 0U;
        }
        return;
    }
    for (i = 0U; i < count && i < (uint8_t)(sizeof(regs) / sizeof(regs[0])); ++i) {
        uint16_t value = 0U;

        rc_out[i] = modbus_bus_read_holding(&s_modbus_bus, slave, regs[i],
                                            &value, 1U);
        val_out[i] = value;
    }
    for (; i < count; ++i) {
        rc_out[i] = MOTOR_ERR_INVALID;
        val_out[i] = 0U;
    }
}

/* 调试：读 YZ-AIM 关键寄存器（modbus使能/输出使能/目标速度/电子齿轮分子/
 * 分母/特殊功能/设备地址/报警），用于定位位置命令无响应问题。 */
void motors_board_debug_read_era(uint8_t slave, int32_t *rc_out,
                                 uint32_t *val_out, uint8_t count)
{
    static const uint16_t regs[8] = {
        0x0000U, 0x0001U, 0x0002U, 0x000AU, 0x000BU, 0x0019U, 0x0015U, 0x000EU
    };
    uint8_t i;

    if (rc_out == NULL || val_out == NULL || count == 0U) {
        return;
    }
    if (motors_ensure_bus() != MOTOR_OK) {
        for (i = 0U; i < count; ++i) {
            rc_out[i] = MOTOR_ERR_IO;
            val_out[i] = 0U;
        }
        return;
    }
    for (i = 0U; i < count && i < 8U; ++i) {
        uint16_t value = 0U;

        rc_out[i] = modbus_bus_read_holding(&s_modbus_bus, slave, regs[i],
                                            &value, 1U);
        val_out[i] = value;
    }
    for (; i < count; ++i) {
        rc_out[i] = MOTOR_ERR_INVALID;
        val_out[i] = 0U;
    }

}

/*
 * 初始化顺序为共享总线、两个步进电机、时代电机。
 * 单个设备启动失败只隔离该设备；已经成功的设备继续发布并提供服务。
 */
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
    /* 不覆盖仍存活的内部对象，也不把半发布状态伪装成新初始化。 */
    if (any_published || s_bus_initialized || s_stepper_1_constructed ||
        s_stepper_2_constructed || s_era_constructed) {
        return MOTOR_ERR_BUSY;
    }

    /*
     * Board 层统一拥有 RS485/Modbus 初始化权，避免 FreeRTOS 和 Board
     * 分别初始化同一个 UART。BSP 会真实校验并配置 UART5 的 19200 8N1。
     * 总线初始化失败属于系统级错误，不能继续启动主机服务。
     */
    ret = motors_ensure_bus();
    if (ret != MOTOR_OK) return ret;

    /*
     * P2-7 修复：无电机台架快速跳过。
     * 三个从站全部无响应时（例如未接 24V / 台架无电机），直接返回成功：
     * 三个轴句柄保持 NULL，主机服务会把这些轴映射为 NOT_INITIALIZED 并继续提供服务，
     * 与"单轴初始化失败"的既有语义一致。
     * 收益：启动阻塞从 ~58 秒（整轴 Modbus 超时累加）降到 ~1.5 秒（3 次探测）。
     */
    {
        bool any_slave = false;
        uint8_t sid;

        /*
         * 【审核修正 P2】探测寄存器改为与真实初始化相同的 0x6007（工作模式寄存器）。
         * 原用 0x0000 存在"设备存在但该寄存器无定义 ⇒ 被误判为不存在"的风险。
         * 同时明确本策略的时序限制：**电机需在 MCU 启动前上电**；
         * 无电机时跳过整轴初始化；后台调用 motors_board_init_axis() 可在设备
         * 后续上电后单独重试，不需要重启整板。
         */
        for (sid = 1U; sid <= 3U; ++sid) {
            /*
             * 审核修正 P2：判据改为"**从站有应答即视为存在**"。
             * - MODBUS_BUS_OK         ：正常应答（该寄存器可读）
             * - MODBUS_BUS_ERR_DEVICE ：从站以 Modbus 异常响应拒绝该地址
             *                           ⇒ **设备在线**，只是该寄存器不适用
             *                             （例如 ERA 使用 0x01/0x02 等自有保持寄存器）
             * - 其它（TIMEOUT / IO）   ：无应答 ⇒ 判定该从站不存在
             * 由此避免"设备存在、但探测寄存器不适用 ⇒ 被判为不存在"的误判。
             */
            ret = motors_probe_slave(sid);
            if (ret == MOTOR_OK) {
                any_slave = true;
                break;
            }
            if (ret != MOTOR_ERR_TIMEOUT) return ret;
        }
        if (!any_slave) {
            g_motor_stepper_1 = NULL;
            g_motor_stepper_2 = NULL;
            g_motor_era = NULL;
            return MOTOR_OK;
        }
    }

    /*
     * 设备级 motor_init() 失败后必须立刻回收该对象可能已经创建的资源。
     * 回收成功后继续尝试其他轴；回收失败则保留构造标志，供停机时重试。
     * 这里故意不把单轴错误返回给调用者：NULL 句柄会由主机服务映射为
     * NOT_INITIALIZED，而其他成功轴仍需继续提供服务。
     */
    ret = motor_stepper_init(&s_motor_stepper_1, s_stepper_1_config.name,
                             &s_stepper_1_config.endpoint,
                             &s_stepper_1_config.stepper_config);
    if (ret == MOTOR_OK) {
        s_stepper_1_constructed = true;
        ret = motor_init(&s_motor_stepper_1.base);
        if (ret == MOTOR_OK) {
            g_motor_stepper_1 = &s_motor_stepper_1.base;
        } else {
            if (motor_deinit(&s_motor_stepper_1.base) == MOTOR_OK) {
                s_stepper_1_constructed = false;
            }
        }
    }

    ret = motor_stepper_init(&s_motor_stepper_2, s_stepper_2_config.name,
                             &s_stepper_2_config.endpoint,
                             &s_stepper_2_config.stepper_config);
    if (ret == MOTOR_OK) {
        s_stepper_2_constructed = true;
        ret = motor_init(&s_motor_stepper_2.base);
        if (ret == MOTOR_OK) {
            g_motor_stepper_2 = &s_motor_stepper_2.base;
        } else {
            if (motor_deinit(&s_motor_stepper_2.base) == MOTOR_OK) {
                s_stepper_2_constructed = false;
            }
        }
    }

    ret = motor_era_init(&s_motor_era, s_era_config.name,
                         &s_era_config.endpoint);
    if (ret == MOTOR_OK) {
        s_era_constructed = true;
        ret = motor_init(&s_motor_era.base);
        if (ret == MOTOR_OK) {
            g_motor_era = &s_motor_era.base;
        } else {
            if (motor_deinit(&s_motor_era.base) == MOTOR_OK) {
                s_era_constructed = false;
            }
        }
    }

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
