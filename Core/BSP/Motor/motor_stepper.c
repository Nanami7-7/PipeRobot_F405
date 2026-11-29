/**
 * @file    motor_stepper.c
 * @brief   PMC006B6 步进电机的原生运动与反馈实现。
 *
 * 位置使用控制器原生位置计数，速度使用手册定义的 pps 等原生单位。
 * 所有通信均通过 modbus_bus 完成，驱动层不直接操作 UART 或 CRC。
 */
#include "motor_stepper.h"

#include "motor_base_internal.h"
#include "motor_stepper_extension.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "common.h"
#include "modbus_bus.h"

/* PMC006B6 的地址使用手册中的对象字典地址。 */
#define PMC_REG_ERROR              ((uint16_t)0x6000U)
/* Bits 5..7 (UVLO/CERR/DERR) of 0x6000 only apply to high-speed torque mode. */
#define PMC_ERROR_MODE_ONLY_BITS   ((uint16_t)0x00E0U)
#define PMC_REG_STATE              ((uint16_t)0x6001U)
#define PMC_REG_VELOCITY           ((uint16_t)0x6003U)
/* 0x6003/4 最大速度为 RAM，上电为 0；移动前速度未设时写这个默认值。 */
#define MOTOR_STEPPER_DEFAULT_VELOCITY 10000
#define PMC_REG_MODE               ((uint16_t)0x6007U)
#define PMC_REG_START_SPEED        ((uint16_t)0x6008U)
#define PMC_REG_STOP_SPEED         ((uint16_t)0x6009U)
#define PMC_REG_ACCELERATION       ((uint16_t)0x600AU)
#define PMC_REG_DECELERATION       ((uint16_t)0x600BU)
#define PMC_REG_MOTOR_POSITION     ((uint16_t)0x600EU)
#define PMC_REG_ENABLE              ((uint16_t)0x6011U)
#define PMC_REG_ABSOLUTE_POSITION  ((uint16_t)0x6044U)
#define PMC_REG_HALT               ((uint16_t)0x6053U)
#define PMC_REG_ENCODER_POSITION   ((uint16_t)0x6089U)
#define PMC_REG_REALTIME_SPEED     ((uint16_t)0x607FU)
#define PMC_REG_PROFILE_ACCEL      ((uint16_t)0x6067U)
#define PMC_REG_PROFILE_DECEL      ((uint16_t)0x6069U)
#define PMC_REG_PROFILE_START      ((uint16_t)0x606BU)
#define PMC_REG_PROFILE_STOP       ((uint16_t)0x606DU)
#define PMC_REG_PROFILE_VELOCITY   ((uint16_t)0x6072U)
#define PMC_REG_PROFILE_POSITION   ((uint16_t)0x6074U)
#define PMC_REG_PROFILE_STATUS     ((uint16_t)0x6071U)
#define PMC_REG_SAVE               ((uint16_t)0x200FU)

/* 系统与通信参数。手册中的“起止地址”存在字节/寄存器表述混用，
 * 当前按设备可实际承载数值的 Modbus 16 位寄存器访问，并在文档中保留实机核对说明。 */
#define PMC_REG_NODE_ID            ((uint16_t)0x2028U)
#define PMC_REG_GROUP_ID           ((uint16_t)0x200EU)
#define PMC_REG_BAUDRATE           ((uint16_t)0x202AU)
#define PMC_REG_NODE_NAME          ((uint16_t)0x101AU)
#define PMC_REG_NODE_NAME_END      ((uint16_t)0x1021U)
#define PMC_REG_HW_VERSION         ((uint16_t)0x1022U)
#define PMC_REG_HW_VERSION_END     ((uint16_t)0x1023U)
#define PMC_REG_SW_VERSION         ((uint16_t)0x1024U)
#define PMC_REG_SW_VERSION_END     ((uint16_t)0x1025U)

/* 基本参数。0x6000/0x6001 虽标为 U8，但手册定义了 bit8，故按 16 位读取。 */
#define PMC_REG_MICROSTEP          ((uint16_t)0x600CU)
#define PMC_REG_PHASE_CURRENT      ((uint16_t)0x600DU)
#define PMC_REG_STALL_STOP         ((uint16_t)0x6043U)
#define PMC_REG_STALL_DETECT       ((uint16_t)0x6039U)
#define PMC_REG_CURRENT_DECAY      ((uint16_t)0x6010U)
#define PMC_REG_EXT_STOP_ENABLE    ((uint16_t)0x6013U)
#define PMC_REG_EXT_STOP_TRIGGER   ((uint16_t)0x6014U)
#define PMC_REG_STOP_DEBOUNCE      ((uint16_t)0x6042U)
#define PMC_REG_GPIO_DIRECTION     ((uint16_t)0x602EU)
#define PMC_REG_GPIO_CONFIGURATION ((uint16_t)0x602FU)
#define PMC_REG_GPIO_VALUE         ((uint16_t)0x6031U)
#define PMC_REG_ENCODER_RESOLUTION ((uint16_t)0x6054U)
#define PMC_REG_KP                 ((uint16_t)0x6057U)
#define PMC_REG_KI                 ((uint16_t)0x6058U)
#define PMC_REG_KD                 ((uint16_t)0x6059U)
#define PMC_REG_PREFILTER          ((uint16_t)0x605AU)
#define PMC_REG_POSTFILTER         ((uint16_t)0x605BU)
#define PMC_REG_STALL_LENGTH       ((uint16_t)0x605CU)
#define PMC_REG_TORQUE_LOOP        ((uint16_t)0x605DU)
#define PMC_REG_AUTO_POWERDOWN     ((uint16_t)0x605EU)
#define PMC_REG_PROFILE_START_SPEED ((uint16_t)0x606BU)
#define PMC_REG_PROFILE_STOP_SPEED  ((uint16_t)0x606DU)
#define PMC_REG_PROFILE_CONTROL    ((uint16_t)0x6070U)
#define PMC_REG_ANALOG_ENABLE      ((uint16_t)0x6077U)
#define PMC_REG_ANALOG_START       ((uint16_t)0x6078U)
#define PMC_REG_ANALOG_INTERVAL    ((uint16_t)0x6079U)
#define PMC_REG_ANALOG_TRIGGER     ((uint16_t)0x607AU)
#define PMC_REG_ANALOG_MIN_POSITION ((uint16_t)0x607BU)
#define PMC_REG_ANALOG_MAX_POSITION ((uint16_t)0x607DU)
#define PMC_REG_ANALOG_VALUE       ((uint16_t)0x609CU)
#define PMC_REG_SYNC_SPEED         ((uint16_t)0x6047U)
#define PMC_REG_SYNC_POSITION      ((uint16_t)0x6049U)
#define PMC_REG_LIMIT_ENABLE       ((uint16_t)0x6061U)
#define PMC_REG_LIMIT_UPPER        ((uint16_t)0x6062U)
#define PMC_REG_LIMIT_LOWER        ((uint16_t)0x6064U)
#define PMC_REG_HOME_SPEED         ((uint16_t)0x6098U)
#define PMC_REG_HOME_DISTANCE     ((uint16_t)0x609AU)
#define PMC_REG_OFFLINE_COUNT      ((uint16_t)0x603BU)
#define PMC_REG_OFFLINE_ENABLE     ((uint16_t)0x603CU)
#define PMC_REG_OFFLINE_POINTER    ((uint16_t)0x603DU)
#define PMC_REG_OFFLINE_INSTRUCTION ((uint16_t)0x603EU)
#define PMC_REG_OFFLINE_SAVE       ((uint16_t)0x6040U)
#define PMC_REG_OFFLINE_TEST       ((uint16_t)0x6041U)

#define PMC_STATE_BIT_STALL        (UINT16_C(1) << 2)
#define PMC_STATE_BIT_BUSY         (UINT16_C(1) << 3)
#define PMC_PROFILE_BIT_REACHED    (UINT16_C(1) << 10)

#define PMC_MODE_BIT(mode)         (UINT32_C(1) << (mode))
#define PMC_MODE_MASK_POSITION     PMC_MODE_BIT(MOTOR_STEPPER_MODE_POSITION)
#define PMC_MODE_MASK_SPEED        PMC_MODE_BIT(MOTOR_STEPPER_MODE_SPEED)
#define PMC_MODE_MASK_PROFILE      (PMC_MODE_BIT(MOTOR_STEPPER_MODE_PP) | \
                                    PMC_MODE_BIT(MOTOR_STEPPER_MODE_PV))
#define PMC_MODE_MASK_ALL          (PMC_MODE_MASK_POSITION | PMC_MODE_MASK_SPEED | \
                                    PMC_MODE_MASK_PROFILE)

static const struct motor_register32 s_pmc_velocity = {
    PMC_REG_VELOCITY, PMC_REG_VELOCITY + 1U
};
static const struct motor_register32 s_pmc_absolute_position = {
    PMC_REG_ABSOLUTE_POSITION, PMC_REG_ABSOLUTE_POSITION + 1U
};
static const struct motor_register32 s_pmc_motor_position = {
    PMC_REG_MOTOR_POSITION, PMC_REG_MOTOR_POSITION + 1U
};
static const struct motor_register32 s_pmc_encoder_position = {
    PMC_REG_ENCODER_POSITION, PMC_REG_ENCODER_POSITION + 1U
};
static const struct motor_register32 s_pmc_realtime_speed = {
    PMC_REG_REALTIME_SPEED, PMC_REG_REALTIME_SPEED + 1U
};
static const struct motor_register32 s_pmc_profile_acceleration = {
    PMC_REG_PROFILE_ACCEL, PMC_REG_PROFILE_ACCEL + 1U
};
static const struct motor_register32 s_pmc_profile_deceleration = {
    PMC_REG_PROFILE_DECEL, PMC_REG_PROFILE_DECEL + 1U
};
static const struct motor_register32 s_pmc_profile_start_speed = {
    PMC_REG_PROFILE_START_SPEED, PMC_REG_PROFILE_START_SPEED + 1U
};
static const struct motor_register32 s_pmc_profile_stop_speed = {
    PMC_REG_PROFILE_STOP_SPEED, PMC_REG_PROFILE_STOP_SPEED + 1U
};
static const struct motor_register32 s_pmc_profile_position = {
    PMC_REG_PROFILE_POSITION, PMC_REG_PROFILE_POSITION + 1U
};
static const struct motor_register32 s_pmc_profile_velocity = {
    PMC_REG_PROFILE_VELOCITY, PMC_REG_PROFILE_VELOCITY + 1U
};
static const struct motor_register32 s_pmc_gpio_configuration = {
    PMC_REG_GPIO_CONFIGURATION, PMC_REG_GPIO_CONFIGURATION + 1U
};
static const struct motor_register32 s_pmc_limit_upper = {
    PMC_REG_LIMIT_UPPER, PMC_REG_LIMIT_UPPER + 1U
};
static const struct motor_register32 s_pmc_limit_lower = {
    PMC_REG_LIMIT_LOWER, PMC_REG_LIMIT_LOWER + 1U
};
static const struct motor_register32 s_pmc_analog_min_position = {
    PMC_REG_ANALOG_MIN_POSITION, PMC_REG_ANALOG_MIN_POSITION + 1U
};
static const struct motor_register32 s_pmc_analog_max_position = {
    PMC_REG_ANALOG_MAX_POSITION, PMC_REG_ANALOG_MAX_POSITION + 1U
};
static const struct motor_register32 s_pmc_sync_speed = {
    PMC_REG_SYNC_SPEED, PMC_REG_SYNC_SPEED + 1U
};
static const struct motor_register32 s_pmc_sync_position = {
    PMC_REG_SYNC_POSITION, PMC_REG_SYNC_POSITION + 1U
};
static const struct motor_register32 s_pmc_home_speed = {
    PMC_REG_HOME_SPEED, PMC_REG_HOME_SPEED + 1U
};
static const struct motor_register32 s_pmc_home_distance = {
    PMC_REG_HOME_DISTANCE, PMC_REG_HOME_DISTANCE + 1U
};

/* 方向寄存器中可配置的 GPIO 位；EXT、编码器输入和保留位不可配置。 */
#define PMC_GPIO_DIRECTION_WRITABLE_MASK \
    ((uint16_t)(UINT16_C(0x007FU) | UINT16_C(0x3800U)))

/* 把总线错误转换为电机公共错误，避免上层依赖 libmodbus 的 errno。 */
static int stepper_map_bus_error(int ret)
{
    if (ret == MODBUS_BUS_OK) return MOTOR_OK;
    if (ret == MODBUS_BUS_ERR_TIMEOUT) return MOTOR_ERR_TIMEOUT;
    if (ret == MODBUS_BUS_ERR_BUSY) return MOTOR_ERR_BUSY;
    if (ret == MODBUS_BUS_ERR_INVALID) return MOTOR_ERR_INVALID;
    if (ret == MODBUS_BUS_ERR_PROTOCOL) return MOTOR_ERR_PROTOCOL;
    if (ret == MODBUS_BUS_ERR_DEVICE) return MOTOR_ERR_DEVICE;
    return MOTOR_ERR_IO;
}

static int stepper_write(struct motor_stepper *self, uint16_t reg, uint16_t value)
{
    return stepper_map_bus_error(modbus_bus_write_register(
        self->endpoint.bus, self->endpoint.slave_id, reg, value));
}

static int stepper_read(struct motor_stepper *self, uint16_t reg, uint16_t *value)
{
    return stepper_map_bus_error(modbus_bus_read_holding(
        self->endpoint.bus, self->endpoint.slave_id, reg, value, 1U));
}

/*
 * PMC006B6 的 32 位量按显式高低字地址写入，避免依赖内存字节序。
 * 注意：手册附录中所有 32 位写入示例都是**两条 0x06 单寄存器写**
 * （先高字后低字），驱动器对 0x10 多寄存器写无响应（实测：0x06 写
 * 使能位成功，0x10 写位置寄存器 100% 超时），因此这里不用 0x10。
 */
static int stepper_write_s32(struct motor_stepper *self,
                             const struct motor_register32 *map,
                             int32_t value)
{
    uint16_t words[2];
    int ret;

    motor_modbus_s32_to_words(value, &words[0], &words[1]);
    ret = stepper_write(self, map->high_reg, words[0]);
    if (ret != MOTOR_OK) {
        return ret;
    }
    return stepper_write(self, (uint16_t)(map->high_reg + 1U), words[1]);
}

static int stepper_write_u32(struct motor_stepper *self,
                             const struct motor_register32 *map,
                             uint32_t value)
{
    uint16_t words[2];
    int ret;

    motor_modbus_u32_to_words(value, &words[0], &words[1]);
    ret = stepper_write(self, map->high_reg, words[0]);
    if (ret != MOTOR_OK) {
        return ret;
    }
    return stepper_write(self, (uint16_t)(map->high_reg + 1U), words[1]);
}

static int stepper_read_s32(struct motor_stepper *self,
                            const struct motor_register32 *map,
                            int32_t *value)
{
    uint16_t words[2];
    int ret = stepper_map_bus_error(modbus_bus_read_holding(
        self->endpoint.bus, self->endpoint.slave_id, map->high_reg, words, 2U));
    if (ret == MOTOR_OK) {
        *value = motor_modbus_s32_from_words(words[0], words[1]);
    }
    return ret;
}

static int stepper_read_u32(struct motor_stepper *self,
                            const struct motor_register32 *map,
                            uint32_t *value)
{
    uint16_t words[2];
    int ret = stepper_map_bus_error(modbus_bus_read_holding(
        self->endpoint.bus, self->endpoint.slave_id, map->high_reg, words, 2U));
    if (ret == MOTOR_OK) {
        *value = motor_modbus_u32_from_words(words[0], words[1]);
    }
    return ret;
}

/*
 * 参数策略表：每个模式和参数组合都明确声明 busy 时的行为。
 * 不能用一个通用“设备空闲”检查覆盖位置、速度和 PP/PV 参数。
 */
enum stepper_parameter_id {
    STEPPER_PARAMETER_RELATIVE_POSITION,
    STEPPER_PARAMETER_ABSOLUTE_POSITION,
    STEPPER_PARAMETER_VELOCITY,
    STEPPER_PARAMETER_ACCELERATION,
    STEPPER_PARAMETER_DECELERATION,
    STEPPER_PARAMETER_MODE
};

enum motor_stepper_busy_policy {
    MOTOR_STEPPER_REQUIRE_IDLE,
    MOTOR_STEPPER_ALLOW_BUSY,
    MOTOR_STEPPER_ALLOW_BUSY_PROFILE
};

struct stepper_parameter_policy {
    enum stepper_parameter_id parameter;
    uint32_t mode_mask;
    enum motor_stepper_busy_policy busy_policy;
};

static const struct stepper_parameter_policy s_stepper_policies[] = {
    { STEPPER_PARAMETER_RELATIVE_POSITION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_ABSOLUTE_POSITION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_VELOCITY, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_VELOCITY, PMC_MODE_MASK_SPEED,
      MOTOR_STEPPER_ALLOW_BUSY },
    { STEPPER_PARAMETER_VELOCITY, PMC_MODE_MASK_PROFILE,
      MOTOR_STEPPER_ALLOW_BUSY_PROFILE },
    { STEPPER_PARAMETER_ACCELERATION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_ACCELERATION, PMC_MODE_MASK_SPEED,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_ACCELERATION, PMC_MODE_MASK_PROFILE,
      MOTOR_STEPPER_ALLOW_BUSY_PROFILE },
    { STEPPER_PARAMETER_DECELERATION, PMC_MODE_MASK_POSITION,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_DECELERATION, PMC_MODE_MASK_SPEED,
      MOTOR_STEPPER_REQUIRE_IDLE },
    { STEPPER_PARAMETER_DECELERATION, PMC_MODE_MASK_PROFILE,
      MOTOR_STEPPER_ALLOW_BUSY_PROFILE },
    { STEPPER_PARAMETER_MODE, PMC_MODE_MASK_ALL,
      MOTOR_STEPPER_REQUIRE_IDLE }
};

static int stepper_mode_is_valid(uint32_t mode)
{
    return mode == MOTOR_STEPPER_MODE_POSITION ||
           mode == MOTOR_STEPPER_MODE_SPEED ||
           mode == MOTOR_STEPPER_MODE_PP ||
           mode == MOTOR_STEPPER_MODE_PV;
}

/*
 * 旧调用者没有填写 allowed_mode_mask 时，兼容地开放全部已知模式。
 * 非零掩码只允许使用头文件中公开的四个工作模式位。
 */
static uint32_t stepper_effective_allowed_mode_mask_value(uint32_t mask)
{
    return mask == 0U ? MOTOR_STEPPER_MODE_MASK_ALL : mask;
}

static uint32_t stepper_effective_allowed_mode_mask(
    const struct motor_stepper *self)
{
    return stepper_effective_allowed_mode_mask_value(
        self->config.allowed_mode_mask);
}

/* 直接读取 0x6007，并拒绝手册之外的模式值；本函数不修改缓存。 */
static int stepper_read_mode(struct motor_stepper *self, uint32_t *mode)
{
    uint16_t raw = 0U;
    int ret;

    if (mode == NULL) return MOTOR_ERR_INVALID;
    ret = stepper_read(self, PMC_REG_MODE, &raw);
    if (ret != MOTOR_OK) {
        return ret;
    }
    if (!stepper_mode_is_valid(raw)) {
        return MOTOR_ERR_PROTOCOL;
    }
    *mode = raw;
    return MOTOR_OK;
}

/* 读取当前工作模式并在成功校验后更新缓存。 */
static int stepper_refresh_mode(struct motor_stepper *self, uint32_t *mode)
{
    uint32_t current_mode;
    int ret;

    if (mode == NULL) return MOTOR_ERR_INVALID;
    ret = stepper_read_mode(self, &current_mode);
    if (ret != MOTOR_OK) {
        return ret;
    }
    self->cached_mode = current_mode;
    self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE;
    *mode = current_mode;
    return MOTOR_OK;
}

/* 读取当前工作模式；缓存只用于减少重复读，不把初始零值当作有效模式。 */
static int stepper_get_current_mode(struct motor_stepper *self, uint32_t *mode)
{
    if (mode == NULL) return MOTOR_ERR_INVALID;
    if ((self->cache_valid_fields & MOTOR_CACHE_VALID_MODE) != 0U) {
        *mode = self->cached_mode;
        return MOTOR_OK;
    }
    return stepper_refresh_mode(self, mode);
}

static const struct stepper_parameter_policy *stepper_find_policy(
    enum stepper_parameter_id parameter, uint32_t mode)
{
    size_t i;
    uint32_t mode_bit;

    if (!stepper_mode_is_valid(mode) || mode >= 32U) return NULL;
    mode_bit = PMC_MODE_BIT(mode);
    for (i = 0U; i < sizeof(s_stepper_policies) / sizeof(s_stepper_policies[0]); ++i) {
        if (s_stepper_policies[i].parameter == parameter &&
            (s_stepper_policies[i].mode_mask & mode_bit) != 0U) {
            return &s_stepper_policies[i];
        }
    }
    return NULL;
}

static int stepper_require_idle(struct motor_stepper *self);

static int stepper_apply_policy(struct motor_stepper *self,
                                enum stepper_parameter_id parameter,
                                uint32_t mode)
{
    const struct stepper_parameter_policy *policy =
        stepper_find_policy(parameter, mode);
    if (policy == NULL) return MOTOR_ERR_INVALID;
    if (policy->busy_policy != MOTOR_STEPPER_REQUIRE_IDLE) return MOTOR_OK;

    return stepper_require_idle(self);
}

static int stepper_require_idle(struct motor_stepper *self)
{
    uint16_t state = 0U;
    int ret = stepper_read(self, PMC_REG_STATE, &state);
    if (ret != MOTOR_OK) return ret;
    return (state & PMC_STATE_BIT_BUSY) != 0U ? MOTOR_ERR_BUSY : MOTOR_OK;
}

static int stepper_check_i32(int64_t value, int32_t *out)
{
    if (out == NULL || value < INT32_MIN || value > INT32_MAX) {
        return MOTOR_ERR_RANGE;
    }
    *out = (int32_t)value;
    return MOTOR_OK;
}


/* 普通位置模式的档位只有 0..8；速度模式允许手册规定的完整 16 位范围。 */
static int stepper_check_basic_u16(uint32_t mode, uint32_t value)
{
    if (value > UINT16_MAX) return MOTOR_ERR_RANGE;
    if (mode == MOTOR_STEPPER_MODE_POSITION && value > 8U) {
        return MOTOR_ERR_RANGE;
    }
    return MOTOR_OK;
}

/*
 * ops 回调先检查共享总线，再读取设备真实工作模式。
 * default_mode 只是 Board 对该轴的期望配置；即使真实 0x6007 与之不一致，
 * 也不在启动阶段强制改写，更不能因此让初始化失败。这样可以避免设备上电
 * 后因非易失参数与软件配置暂时不同而被错误阻断，同时缓存的仍是真实读值。
 */
static bool stepper_retryable_error(int err)
{
    return err == MOTOR_ERR_TIMEOUT || err == MOTOR_ERR_IO ||
           err == MOTOR_ERR_PROTOCOL;
}

static int stepper_clear_mode_only_errors(struct motor_stepper *self);

static int stepper_init_op(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t actual_mode;
    int ret;

    if (!modbus_bus_is_initialized(self->endpoint.bus)) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    ret = stepper_refresh_mode(self, &actual_mode);
    if (ret != MOTOR_OK) {
        return ret;
    }
    (void)actual_mode;
    /* Power-up can latch the mode-dependent error bits; clear them once. */
    ret = stepper_clear_mode_only_errors(self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    /* 有意不比较失败：default_mode 不是启动时的强制写入命令。 */
    return MOTOR_OK;
}

/*
 * 0x6000 的 bit5/6/7（UVLO/CERR/DERR）按手册只在高速力矩模式有效。
 * 位置/速度模式下它们是上电或对磁过程留下的陈旧标志，写 1 即清除；
 * bit0-4 的过热/过流/相错误不动，真实故障会立即重新置位。
 * 返回写操作结果；调用方按需决定是否阻断后续动作。
 */
static int stepper_clear_mode_only_errors(struct motor_stepper *self)
{
    uint16_t alarm = 0U;
    int ret = stepper_read(self, PMC_REG_ERROR, &alarm);

    if (ret != MOTOR_OK) {
        return ret;
    }
    if ((alarm & PMC_ERROR_MODE_ONLY_BITS) == 0U) {
        return MOTOR_OK;
    }
    return stepper_write(self, PMC_REG_ERROR,
                         (uint16_t)PMC_ERROR_MODE_ONLY_BITS);
}

static int stepper_enable(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    /* Enabling re-runs the drive's magnetic calibration, which can latch the
     * mode-only error bits again.  Clear them first (best effort).  The
     * enable write is idempotent, so it is retried a couple of times on a
     * marginal bus. */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        (void)stepper_clear_mode_only_errors(self);
        ret = stepper_write(self, PMC_REG_ENABLE, 1U);
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    return ret;
}

static int stepper_disable(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    /* 失能写同样幂等；总线丢包时重试几次，避免 DISABLE 偶发 0x0009 超时。 */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        ret = stepper_write(self, PMC_REG_ENABLE, 0U);
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    return ret;
}

/* 0x6053「终止运动」写 1 触发停止后会在驱动器内锁存为 1（实测停止后读回
 * 仍为 1）。锁存期间驱动器拒绝新的位置命令，因此停止后、以及每次运动前
 * 都要把它释放回 0。写 0 幂等且不会续走已被终止的运动。 */
static int stepper_release_halt(struct motor_stepper *self, unsigned attempts)
{
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    for (attempt = 0U; attempt < attempts; ++attempt) {
        ret = stepper_write(self, PMC_REG_HALT, 0U);
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    return ret;
}

static int stepper_stop(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    /* 0x6053 是手册定义的终止运动寄存器，不等同于快速停止。
     * 停止属于安全操作，总线被状态轮询占满时单次写会偶发 0x0009 超时；
     * 写 1 幂等，因此按 stepper_disable 的做法重试。 */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        ret = stepper_write(self, PMC_REG_HALT, 1U);
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    if (ret != MOTOR_OK) {
        return ret;
    }

    /* 释放锁存：驱动器已经停下，写 0 是安全的。释放失败不否定「已经停下」
     * 这个安全事实，保留给下一次运动前再次释放，因此这里忽略返回值。 */
    (void)stepper_release_halt(self, 2U);
    return MOTOR_OK;
}

static int stepper_clear_fault(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;

    /* 0x6000 错误寄存器：写 0xFF 清除全部错误位，写 0 没有清除语义。 */
    ret = stepper_write(self, PMC_REG_ERROR, 0xFFU);
    if (ret != MOTOR_OK) {
        return ret;
    }
    /* 0x6001 控制器状态的堵转位(bit2)是写 1 清除；stepper_status 的 FAULT
     * 标志位来自它，只清 0x6000 不足以熄灭 FAULT。 */
    return stepper_write(self, PMC_REG_STATE, (uint16_t)PMC_STATE_BIT_STALL);
}

static int stepper_get_alarm(struct motor_base *me, uint32_t *alarm)
{
    uint16_t raw;
    int ret = stepper_read(container_of(me, struct motor_stepper, base),
                           PMC_REG_ERROR, &raw);
    if (ret == MOTOR_OK) *alarm = raw;
    return ret;
}

/*
 * One full status read sequence.  A marginal RS485 bus loses individual
 * transactions at random; a multi-register sequence fails as soon as one
 * read fails.  stepper_status() retries this whole sequence once, which
 * restores a usable update rate without changing the bus itself.
 */
static int stepper_status_once(struct motor_stepper *self,
                               struct motor_status *out)
{
    struct motor_status next;
    uint16_t alarm = 0U;
    uint16_t state = 0U;
    uint16_t enable = 0U;
    uint16_t profile_status = 0U;
    uint16_t raw_mode = 0U;
    uint32_t mode;
    int32_t position = 0;
    int32_t velocity = 0;
    int ret;

    if (out == NULL) return MOTOR_ERR_INVALID;
    memset(&next, 0, sizeof(next));

    ret = stepper_read(self, PMC_REG_ERROR, &alarm);
    if (ret != MOTOR_OK) return ret;
    /* The drive latches bits 5..7 (UVLO/CERR/DERR) on power-up and on every
     * enable while running its magnetic calibration.  They only apply to
     * high-speed torque mode, which this firmware never configures, so they
     * are stale flags here.  Clear them on the drive (best effort) and keep
     * them out of the reported alarm; bits 0..4 stay untouched. */
    if ((alarm & PMC_ERROR_MODE_ONLY_BITS) != 0U) {
        (void)stepper_write(self, PMC_REG_ERROR,
                            (uint16_t)PMC_ERROR_MODE_ONLY_BITS);
        alarm &= (uint16_t)~(uint16_t)PMC_ERROR_MODE_ONLY_BITS;
    }
    ret = stepper_read(self, PMC_REG_STATE, &state);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_ENABLE, &enable);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_motor_position, &position);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_MODE, &raw_mode);
    if (ret != MOTOR_OK) return ret;
    mode = raw_mode;

    /* 开环设备不能读取闭环专属实时速度寄存器。 */
    if (self->config.control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP) {
        ret = stepper_read_s32(self, &s_pmc_realtime_speed, &velocity);
        if (ret != MOTOR_OK) return ret;
    }

    /* 只有 PP 模式有手册明确的目标到达位。 */
    if (mode == MOTOR_STEPPER_MODE_PP) {
        ret = stepper_read(self, PMC_REG_PROFILE_STATUS, &profile_status);
        if (ret != MOTOR_OK) return ret;
    }

    next.valid_fields = MOTOR_STATUS_VALID_ALARM | MOTOR_STATUS_VALID_POSITION;
    next.alarm_code = alarm;
    next.position = position;
    if (self->config.control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP) {
        next.valid_fields |= MOTOR_STATUS_VALID_VELOCITY;
        next.velocity = velocity;
    }

    if (enable != 0U) next.state_flags |= MOTOR_STATE_ENABLED;
    if ((state & PMC_STATE_BIT_BUSY) != 0U) {
        next.state_flags |= MOTOR_STATE_RUNNING | MOTOR_STATE_BUSY;
    }
    if (mode == MOTOR_STEPPER_MODE_PP &&
        (profile_status & PMC_PROFILE_BIT_REACHED) != 0U) {
        next.state_flags |= MOTOR_STATE_TARGET_REACHED;
    }
    if (alarm != 0U || (state & PMC_STATE_BIT_STALL) != 0U) {
        next.state_flags |= MOTOR_STATE_FAULT;
    }

    /* 全部读取成功后再更新缓存，失败时保留旧缓存和旧有效位。 */
    self->cached_controller_state = state;
    self->cached_alarm_status = alarm;
    self->cached_enable_value = enable;
    self->controller_cache_valid_fields =
        MOTOR_STEPPER_CACHE_VALID_CONTROLLER_STATE |
        MOTOR_STEPPER_CACHE_VALID_ALARM_STATUS |
        MOTOR_STEPPER_CACHE_VALID_ENABLE_VALUE;
    if (mode == MOTOR_STEPPER_MODE_PP) {
        self->cached_profile_status = profile_status;
        self->controller_cache_valid_fields |= MOTOR_STEPPER_CACHE_VALID_PROFILE_STATUS;
    }
    self->cached_mode = mode;
    self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE | MOTOR_CACHE_VALID_POSITION;
    self->cached_position = position;
    if (self->config.control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP) {
        self->cached_velocity = velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    *out = next;
    return MOTOR_OK;
}

static int stepper_status(struct motor_base *me, struct motor_status *status)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    struct motor_status next;
    unsigned attempt;
    int ret;

    if (status == NULL) return MOTOR_ERR_INVALID;
    for (attempt = 0U; attempt < 2U; ++attempt) {
        ret = stepper_status_once(self, &next);
        if (ret == MOTOR_OK) {
            break;
        }
    }
    if (ret != MOTOR_OK) {
        /* Keep the previous cache and validity; the caller reports the last
         * known-good status instead of a hole. */
        return ret;
    }
    *status = next;
    return MOTOR_OK;
}

/* 相对运动只对应基础位置模式；PP/PV 目标由专属 profile 扩展接口设置。 */
static int stepper_move_relative(struct motor_base *me, int64_t position);
static int stepper_move_absolute(struct motor_base *me, int64_t position);

/* 按输出角度相对运动：内部按减速比换算成电机计数后走相对位移。 */
static int stepper_move_relative_degrees(struct motor_base *me, int32_t degrees)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int64_t counts;
    int64_t num;
    int64_t den;

    if (degrees == 0) {
        return MOTOR_ERR_RANGE;
    }
    if (self->config.reduction_num == 0U || self->config.reduction_den == 0U) {
        return MOTOR_ERR_RANGE;
    }
    num = (int64_t)degrees * MOTOR_STEPPER_ENCODER_COUNTS_PER_REV *
          (int64_t)self->config.reduction_num;
    den = 360 * (int64_t)self->config.reduction_den;
    if (num >= 0) {
        num += den / 2;
    } else {
        num -= den / 2;
    }
    counts = num / den;
    if (counts == 0) {
        return MOTOR_ERR_RANGE;
    }
    return stepper_move_relative(me, counts);
}

/* 相对运动改走「读当前位置 + 绝对定位目标」，使命令幂等、可在总线丢包时
 * 安全重试（重发同一目标不会走两倍）。调用前电机须空闲（由绝对定位的
 * require_idle 策略保证）。绝对位置 0 是手册定义的错误输入。 */
static int stepper_move_relative(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t current = 0;
    int64_t target;
    unsigned attempt;
    int ret;

    if (position == 0) {
        return MOTOR_ERR_RANGE;
    }
    for (attempt = 0U; attempt < 3U; ++attempt) {
        ret = stepper_read_s32(self, &s_pmc_motor_position, &current);
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    if (ret != MOTOR_OK) {
        return ret;
    }
    target = (int64_t)current + position;
    return stepper_move_absolute(me, target);
}

/* 转到零点参考下的绝对角度（方案 A）：目标 = 零点 + 角度换算成的计数。 */
static int stepper_move_absolute_degrees(struct motor_base *me, int32_t degrees)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int64_t counts;
    int64_t num;
    int64_t den;
    int64_t target;

    if (self->zero_valid == 0U) {
        return MOTOR_ERR_NOT_INITIALIZED;
    }
    if (self->config.reduction_num == 0U || self->config.reduction_den == 0U) {
        return MOTOR_ERR_RANGE;
    }
    num = (int64_t)degrees * MOTOR_STEPPER_ENCODER_COUNTS_PER_REV *
          (int64_t)self->config.reduction_num;
    den = 360 * (int64_t)self->config.reduction_den;
    if (num >= 0) {
        num += den / 2;
    } else {
        num -= den / 2;
    }
    counts = num / den;
    target = (int64_t)self->zero_position + counts;
    return stepper_move_absolute(me, target);
}

/* 绝对位置为 0 是手册定义的错误输入，必须在任何总线访问前拒绝。 */
static int stepper_move_absolute(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    unsigned attempt;
    int ret;

    if (position == 0) return MOTOR_ERR_RANGE;
    ret = stepper_check_i32(position, &value);
    if (ret != MOTOR_OK) return ret;

    /* 位置软限位：非 0/0 时拒绝超程目标（保护直线轴机械行程）。 */
    if ((self->config.limit_min != 0 || self->config.limit_max != 0) &&
        (value < self->config.limit_min || value > self->config.limit_max)) {
        return MOTOR_ERR_RANGE;
    }

    /* 上电或上次停止可能留下 0x6053=1 的锁存，挡住位置命令。运动前先释放；
     * 释放失败则本次移动无法被驱动器接受，直接返回错误而不是静默不动。 */
    ret = stepper_release_halt(self, 2U);
    if (ret != MOTOR_OK) {
        return ret;
    }

    /* 0x6003/4 最大速度为 RAM，上电为 0；速度未设时移动命令会被接受但
     * 电机不走。不能只看 cached_velocity：影子缓存非 0 而设备侧已被清 0 时
     * （驱动器掉电/复位后会出现），会一直"命令成功但不动"。
     * 因此这里直接读回设备值，为 0 就补写默认速度。 */
    {
        int32_t device_velocity = 0;

        if (stepper_read_s32(self, &s_pmc_velocity, &device_velocity) != MOTOR_OK ||
            device_velocity == 0) {
            (void)stepper_write_s32(self, &s_pmc_velocity,
                                    MOTOR_STEPPER_DEFAULT_VELOCITY);
            self->cached_velocity = MOTOR_STEPPER_DEFAULT_VELOCITY;
            self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
        } else {
            self->cached_velocity = device_velocity;
            self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
        }
    }

    /* The same absolute target is idempotent, so retry on a marginal bus. */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        uint32_t mode;

        ret = stepper_get_current_mode(self, &mode);
        if (ret == MOTOR_OK) {
            ret = stepper_apply_policy(self, STEPPER_PARAMETER_ABSOLUTE_POSITION, mode);
        }
        if (ret == MOTOR_OK) {
            ret = stepper_write_s32(self, &s_pmc_absolute_position, value);
        }
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    return ret;
}

static int stepper_set_velocity(struct motor_base *me, int32_t velocity)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    unsigned attempt;
    int ret = MOTOR_ERR_IO;

    /* The write is idempotent (same speed value), so retry on a marginal bus. */
    for (attempt = 0U; attempt < 3U; ++attempt) {
        const struct motor_register32 *map = &s_pmc_velocity;
        uint32_t mode;

        ret = stepper_get_current_mode(self, &mode);
        if (ret == MOTOR_OK) {
            ret = stepper_apply_policy(self, STEPPER_PARAMETER_VELOCITY, mode);
        }
        if (ret == MOTOR_OK && (mode == MOTOR_STEPPER_MODE_PP ||
                                mode == MOTOR_STEPPER_MODE_PV)) {
            map = &s_pmc_profile_velocity;
        }
        if (ret == MOTOR_OK) {
            ret = stepper_write_s32(self, map, velocity);
        }
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    if (ret == MOTOR_OK) {
        self->cached_velocity = velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return ret;
}

static int stepper_get_velocity(struct motor_base *me, int32_t *velocity)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int ret;

    if (self->config.control_mode == MOTOR_STEPPER_CONTROL_OPEN_LOOP) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    ret = stepper_read_s32(self, &s_pmc_realtime_speed, velocity);
    if (ret == MOTOR_OK) {
        self->cached_velocity = *velocity;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return ret;
}

static int stepper_set_acceleration(struct motor_base *me, uint32_t acceleration)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t mode;
    int ret = stepper_get_current_mode(self, &mode);

    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_ACCELERATION, mode);
    }
    if (ret != MOTOR_OK) return ret;

    if (mode == MOTOR_STEPPER_MODE_PP || mode == MOTOR_STEPPER_MODE_PV) {
        return stepper_write_u32(self, &s_pmc_profile_acceleration, acceleration);
    }
    ret = stepper_check_basic_u16(mode, acceleration);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_ACCELERATION,
                                              (uint16_t)acceleration);
    return ret;
}

static int stepper_set_deceleration(struct motor_base *me, uint32_t deceleration)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t mode;
    int ret = stepper_get_current_mode(self, &mode);

    if (ret == MOTOR_OK) {
        ret = stepper_apply_policy(self, STEPPER_PARAMETER_DECELERATION, mode);
    }
    if (ret != MOTOR_OK) return ret;

    if (mode == MOTOR_STEPPER_MODE_PP || mode == MOTOR_STEPPER_MODE_PV) {
        return stepper_write_u32(self, &s_pmc_profile_deceleration, deceleration);
    }
    ret = stepper_check_basic_u16(mode, deceleration);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_DECELERATION,
                                              (uint16_t)deceleration);
    return ret;
}

static int stepper_get_position(struct motor_base *me, int64_t *position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    int ret = stepper_read_s32(self, &s_pmc_motor_position, &value);
    if (ret == MOTOR_OK) {
        *position = value;
        self->cached_position = value;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_POSITION;
    }
    return ret;
}

/* 写电机位置（0x600e/f）用于零位对齐。同一位置值重复写入幂等，故可重试。 */
static int stepper_set_position(struct motor_base *me, int64_t position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    unsigned attempt;
    int ret = stepper_check_i32(position, &value);

    if (ret != MOTOR_OK) {
        return ret;
    }
    for (attempt = 0U; attempt < 3U; ++attempt) {
        ret = stepper_write_s32(self, &s_pmc_motor_position, value);
        if (ret == MOTOR_OK || !stepper_retryable_error(ret)) {
            break;
        }
    }
    if (ret == MOTOR_OK) {
        self->cached_position = value;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_POSITION;
    }
    return ret;
}

/* 方案 A 软件偏置：把当前电机位置记录为零点参考。 */
static int stepper_set_zero(struct motor_base *me)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t current = 0;
    int ret = stepper_read_s32(self, &s_pmc_motor_position, &current);

    if (ret != MOTOR_OK) {
        return ret;
    }
    self->zero_position = current;
    self->zero_valid = 1U;
    return MOTOR_OK;
}

static int stepper_get_encoder_position(struct motor_base *me, int64_t *position)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    int32_t value;
    int ret;

    if (self->config.feedback_type == MOTOR_STEPPER_FEEDBACK_NONE) {
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    ret = stepper_read_s32(self, &s_pmc_encoder_position, &value);
    if (ret == MOTOR_OK) *position = value;
    return ret;
}

static int stepper_set_mode(struct motor_base *me, uint32_t mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    uint32_t verified_mode;
    int ret;

    if (!stepper_mode_is_valid(mode)) return MOTOR_ERR_RANGE;
    if ((stepper_effective_allowed_mode_mask(self) &
         (UINT32_C(1) << mode)) == 0U) {
        /* 模式值本身合法，但被当前轴的配置策略禁止。 */
        return MOTOR_ERR_NOT_IMPLEMENTED;
    }
    ret = stepper_apply_policy(self, STEPPER_PARAMETER_MODE, mode);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_write(self, PMC_REG_MODE, (uint16_t)mode);
    if (ret != MOTOR_OK) {
        return ret;
    }

    /* 写入成功不等于设备已经接受；必须读回 0x6007 后才能更新缓存。 */
    ret = stepper_read_mode(self, &verified_mode);
    if (ret != MOTOR_OK) {
        self->cache_valid_fields &= ~MOTOR_CACHE_VALID_MODE;
        return ret;
    }
    if (verified_mode != mode) {
        /* 读回不一致时设备状态未知，不能保留旧缓存继续误导上层。 */
        self->cache_valid_fields &= ~MOTOR_CACHE_VALID_MODE;
        return MOTOR_ERR_PROTOCOL;
    }
    self->cached_mode = verified_mode;
    self->cache_valid_fields |= MOTOR_CACHE_VALID_MODE;
    return MOTOR_OK;
}

static int stepper_get_mode(struct motor_base *me, uint32_t *mode)
{
    struct motor_stepper *self = container_of(me, struct motor_stepper, base);
    return stepper_get_current_mode(self, mode);
}

static int stepper_save(struct motor_base *me)
{
    /* 0x200F 表格标为只读，但手册正文明确 2 表示保存对象字典。 */
    return stepper_write(container_of(me, struct motor_stepper, base),
                         PMC_REG_SAVE, 2U);
}

static int stepper_read_parameter(struct motor_base *me,
                                  uint16_t address,
                                  uint32_t *value)
{
    uint16_t raw;
    int ret = stepper_read(container_of(me, struct motor_stepper, base),
                           address, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return ret;
}

static int stepper_write_parameter(struct motor_base *me,
                                   uint16_t address,
                                   uint32_t value)
{
    if (value > UINT16_MAX) return MOTOR_ERR_RANGE;
    return stepper_write(container_of(me, struct motor_stepper, base),
                         address, (uint16_t)value);
}

static const struct motor_ops stepper_ops = {
    .capability_mask = MOTOR_CAP_ENABLE | MOTOR_CAP_DISABLE |
                       MOTOR_CAP_STOP | MOTOR_CAP_CLEAR_FAULT,
    .init = stepper_init_op,
    .deinit = NULL,
    .enable = stepper_enable,
    .disable = stepper_disable,
    .stop = stepper_stop,
    .quick_stop = NULL,
    .reset = NULL,
    .clear_fault = stepper_clear_fault
};

static const struct motor_motion_ops stepper_motion_ops = {
    .capability_mask = MOTOR_CAP_MOVE_RELATIVE | MOTOR_CAP_MOVE_ABSOLUTE |
                       MOTOR_CAP_MOVE_RELATIVE_DEGREES |
                       MOTOR_CAP_MOVE_ABSOLUTE_DEGREES |
                       MOTOR_CAP_SET_VELOCITY | MOTOR_CAP_SET_ACCELERATION |
                       MOTOR_CAP_SET_DECELERATION,
    .move_relative = stepper_move_relative,
    .move_relative_degrees = stepper_move_relative_degrees,
    .move_absolute_degrees = stepper_move_absolute_degrees,
    .move_absolute = stepper_move_absolute,
    .set_velocity = stepper_set_velocity,
    .set_acceleration = stepper_set_acceleration,
    .set_deceleration = stepper_set_deceleration,
    .home = NULL
};

static const struct motor_feedback_ops stepper_feedback_open_loop_ops = {
    .capability_mask = MOTOR_CAP_GET_POSITION | MOTOR_CAP_GET_ALARM |
                       MOTOR_CAP_GET_STATUS,
    .get_position = stepper_get_position,
    .get_encoder_position = NULL,
    .get_velocity = NULL,
    .get_current = NULL,
    .get_temperature = NULL,
    .get_alarm = stepper_get_alarm,
    .get_status = stepper_status
};

static const struct motor_feedback_ops stepper_feedback_closed_loop_ops = {
    .capability_mask = MOTOR_CAP_GET_POSITION | MOTOR_CAP_GET_ENCODER_POSITION |
                       MOTOR_CAP_GET_VELOCITY | MOTOR_CAP_GET_ALARM |
                       MOTOR_CAP_GET_STATUS,
    .get_position = stepper_get_position,
    .get_encoder_position = stepper_get_encoder_position,
    .get_velocity = stepper_get_velocity,
    .get_current = NULL,
    .get_temperature = NULL,
    .get_alarm = stepper_get_alarm,
    .get_status = stepper_status
};

static const struct motor_config_ops stepper_config_ops = {
    .capability_mask = MOTOR_CAP_SET_MODE | MOTOR_CAP_GET_MODE |
                       MOTOR_CAP_SET_POSITION | MOTOR_CAP_SET_ZERO |
                       MOTOR_CAP_SAVE_PARAMETERS | MOTOR_CAP_READ_PARAMETER |
                       MOTOR_CAP_WRITE_PARAMETER,
    .set_mode = stepper_set_mode,
    .get_mode = stepper_get_mode,
    .set_position = stepper_set_position,
    .set_zero = stepper_set_zero,
    .save_parameters = stepper_save,
    .read_parameter = stepper_read_parameter,
    .write_parameter = stepper_write_parameter
};


/* ---------------- PMC006B6 专属扩展：公共锁和能力检查 ---------------- */

static int stepper_extension_begin(struct motor_base *base,
                                   motor_stepper_feature_mask_t feature,
                                   struct motor_stepper **self)
{
    struct motor_stepper *object;
    int ret;

    if (self == NULL) {
        return motor_base_store_result_for_extension(base, MOTOR_ERR_INVALID);
    }

    ret = motor_base_lock_for_extension(base);
    if (ret != MOTOR_OK) {
        return motor_base_store_result_for_extension(base, ret);
    }

    if (base->ops != &stepper_ops) {
        motor_base_unlock_for_extension(base);
        return motor_base_store_result_for_extension(base, MOTOR_ERR_INVALID);
    }

    object = container_of(base, struct motor_stepper, base);
    if ((object->config.feature_mask & feature) == 0U) {
        motor_base_unlock_for_extension(base);
        return motor_base_store_result_for_extension(base, MOTOR_ERR_NOT_IMPLEMENTED);
    }

    *self = object;
    return MOTOR_OK;
}

static int stepper_extension_finish(struct motor_base *base, int ret)
{
    ret = motor_base_store_result_for_extension(base, ret);
    motor_base_unlock_for_extension(base);
    return ret;
}

static int stepper_extension_error(struct motor_base *base, int ret)
{
    return motor_base_store_result_for_extension(base, ret);
}

static int stepper_require_open_loop(const struct motor_stepper *self)
{
    return self->config.control_mode == MOTOR_STEPPER_CONTROL_OPEN_LOOP ?
           MOTOR_OK : MOTOR_ERR_NOT_IMPLEMENTED;
}

static int stepper_require_closed_loop(const struct motor_stepper *self)
{
    return self->config.control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP ?
           MOTOR_OK : MOTOR_ERR_NOT_IMPLEMENTED;
}

/* 只有 PP/PV 模式定义了 0x6067~0x6075 和 0x6070/0x6071。 */
static int stepper_require_profile_mode(struct motor_stepper *self,
                                        uint32_t *mode)
{
    int ret = stepper_get_current_mode(self, mode);
    if (ret != MOTOR_OK) {
        return ret;
    }
    return (*mode == MOTOR_STEPPER_MODE_PP ||
            *mode == MOTOR_STEPPER_MODE_PV) ? MOTOR_OK : MOTOR_ERR_INVALID;
}

static int stepper_read_u8(struct motor_stepper *self,
                           uint16_t reg,
                           uint8_t *value)
{
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) {
        return MOTOR_ERR_INVALID;
    }
    ret = stepper_read(self, reg, &raw);
    if (ret != MOTOR_OK) {
        return ret;
    }
    if (raw > UINT8_MAX) {
        return MOTOR_ERR_PROTOCOL;
    }
    *value = (uint8_t)raw;
    return MOTOR_OK;
}

static int stepper_write_u8(struct motor_stepper *self,
                            uint16_t reg,
                            uint8_t value)
{
    return stepper_write(self, reg, (uint16_t)value);
}

/* ROM 参数只能在设备空闲且未使能时修改，避免在线改变通信和控制配置。 */
static int stepper_require_offline(struct motor_stepper *self)
{
    uint16_t enable = 0U;
    int ret = stepper_require_idle(self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_read(self, PMC_REG_ENABLE, &enable);
    if (ret != MOTOR_OK) {
        return ret;
    }
    return enable == 0U ? MOTOR_OK : MOTOR_ERR_BUSY;
}

static int stepper_check_node_or_group_id(uint8_t value)
{
    return (value >= 1U && value <= 127U) ? MOTOR_OK : MOTOR_ERR_RANGE;
}

static int stepper_check_baudrate(uint32_t value)
{
    switch (value) {
    case 4800U:
    case 9600U:
    case 19200U:
    case 38400U:
    case 51200U:
    case 115200U:
        return MOTOR_OK;
    default:
        return MOTOR_ERR_RANGE;
    }
}

/*
 * 节点名和版本在手册中用“起止地址”表示，具体是字节地址还是 16 位寄存器
 * 地址需要实机核对。当前按连续 16 位寄存器读取，并按 Modbus 大端字节顺序
 * 拼接 ASCII 字符；如果实机返回低字节优先，应在此处集中调整，不扩散到业务层。
 */
static int stepper_read_ascii_range(struct motor_stepper *self,
                                    uint16_t start,
                                    uint16_t end,
                                    char *buffer,
                                    size_t capacity)
{
    uint16_t words[8];
    char text[sizeof(words) * 2U + 1U];
    uint16_t count;
    size_t length = 0U;
    size_t i;
    int ret;

    if (buffer == NULL || capacity == 0U || end < start) {
        return MOTOR_ERR_INVALID;
    }
    count = (uint16_t)(end - start + 1U);
    if (count > (uint16_t)(sizeof(words) / sizeof(words[0]))) {
        return MOTOR_ERR_RANGE;
    }

    ret = stepper_map_bus_error(modbus_bus_read_holding(
        self->endpoint.bus, self->endpoint.slave_id, start, words, count));
    if (ret != MOTOR_OK) {
        return ret;
    }

    for (i = 0U; i < count; ++i) {
        uint8_t bytes[2];
        size_t j;

        bytes[0] = (uint8_t)(words[i] >> 8);
        bytes[1] = (uint8_t)(words[i] & 0xFFU);
        for (j = 0U; j < 2U; ++j) {
            if (bytes[j] == 0U) {
                i = count;
                break;
            }
            text[length++] = (char)bytes[j];
        }
    }

    if (length + 1U > capacity) {
        return MOTOR_ERR_RANGE;
    }
    text[length] = '\0';
    (void)memcpy(buffer, text, length + 1U);
    return MOTOR_OK;
}

/* ---------------- 系统与通信参数 ---------------- */

static int stepper_system_read_node_id(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_NODE_ID, &raw);
    if (ret == MOTOR_OK && raw > 127U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_system_write_node_id_offline(struct motor_base *base,
                                                uint8_t value)
{
    struct motor_stepper *self;
    int ret = stepper_check_node_or_group_id(value);

    if (ret != MOTOR_OK) return stepper_extension_error(base, ret);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_NODE_ID, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_read_group_id(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_GROUP_ID, &raw);
    if (ret == MOTOR_OK && raw > 127U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_system_write_group_id_offline(struct motor_base *base,
                                                 uint8_t value)
{
    struct motor_stepper *self;
    int ret = stepper_check_node_or_group_id(value);

    if (ret != MOTOR_OK) return stepper_extension_error(base, ret);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_GROUP_ID, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_read_baudrate(struct motor_base *base,
                                        uint32_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_BAUDRATE, &raw);
    if (ret == MOTOR_OK) ret = stepper_check_baudrate(raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_system_write_baudrate_offline(struct motor_base *base,
                                                 uint32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_check_baudrate(value);

    if (ret != MOTOR_OK) return stepper_extension_error(base, ret);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_BAUDRATE,
                                              (uint16_t)value);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_read_node_name(struct motor_base *base,
                                         char *buffer,
                                         size_t capacity)
{
    struct motor_stepper *self;
    int ret;

    if (buffer == NULL || capacity == 0U) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_ascii_range(self, PMC_REG_NODE_NAME,
                                   PMC_REG_NODE_NAME_END, buffer, capacity);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_read_hardware_version(struct motor_base *base,
                                                char *buffer,
                                                size_t capacity)
{
    struct motor_stepper *self;
    int ret;

    if (buffer == NULL || capacity == 0U) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_ascii_range(self, PMC_REG_HW_VERSION,
                                   PMC_REG_HW_VERSION_END, buffer, capacity);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_read_software_version(struct motor_base *base,
                                                char *buffer,
                                                size_t capacity)
{
    struct motor_stepper *self;
    int ret;

    if (buffer == NULL || capacity == 0U) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_ascii_range(self, PMC_REG_SW_VERSION,
                                   PMC_REG_SW_VERSION_END, buffer, capacity);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_control(struct motor_base *base, uint16_t command)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYSTEM, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_SAVE, command);
    return stepper_extension_finish(base, ret);
}

static int stepper_system_save(struct motor_base *base)
{
    return stepper_system_control(base, 2U);
}

static int stepper_system_restore_factory(struct motor_base *base)
{
    /* 恢复出厂设置是破坏性控制命令，不能伪装成 motor_reset。 */
    return stepper_system_control(base, 3U);
}

static int stepper_system_enter_bootloader(struct motor_base *base)
{
    return stepper_system_control(base, 1U);
}

/* ---------------- 基本参数 ---------------- */

static int stepper_basic_read_microstep(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_MICROSTEP, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_check_microstep(uint16_t value)
{
    switch (value) {
    case 0U: case 2U: case 4U: case 8U: case 16U:
    case 32U: case 64U: case 128U:
        return MOTOR_OK;
    default:
        return MOTOR_ERR_RANGE;
    }
}

static int stepper_basic_write_microstep(struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    int ret = stepper_check_microstep(value);

    if (ret != MOTOR_OK) return stepper_extension_error(base, ret);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_MICROSTEP, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_read_phase_current(struct motor_base *base,
                                            uint16_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_PHASE_CURRENT, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_write_phase_current(struct motor_base *base,
                                             uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 2000U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_PHASE_CURRENT, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_read_motor_position(struct motor_base *base,
                                             int32_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_motor_position, value);
    if (ret == MOTOR_OK) {
        self->cached_position = *value;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_POSITION;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_write_motor_position(struct motor_base *base,
                                              int32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_motor_position, value);
    if (ret == MOTOR_OK) {
        self->cached_position = value;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_POSITION;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_read_stall_stop(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_open_loop(self);
    if (ret == MOTOR_OK) ret = stepper_read(self, PMC_REG_STALL_STOP, &raw);
    if (ret == MOTOR_OK && raw > 1U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_write_stall_stop(struct motor_base *base, uint8_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 1U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_open_loop(self);
    if (ret == MOTOR_OK) ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_STALL_STOP, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_read_stall_detection(struct motor_base *base,
                                              uint16_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_open_loop(self);
    if (ret == MOTOR_OK) ret = stepper_read(self, PMC_REG_STALL_DETECT, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_write_stall_detection(struct motor_base *base,
                                               uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    /* b7..b15 保留，不能把保留位写回设备。 */
    if ((value & UINT16_C(0xFF80)) != 0U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_open_loop(self);
    if (ret == MOTOR_OK) ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_STALL_DETECT, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_read_current_decay(struct motor_base *base,
                                             uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_CURRENT_DECAY, &raw);
    if (ret == MOTOR_OK && raw > UINT8_MAX) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_write_current_decay(struct motor_base *base,
                                              uint8_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_CURRENT_DECAY, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_read_terminate(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_HALT, &raw);
    if (ret == MOTOR_OK && raw > UINT8_MAX) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_basic_write_terminate(struct motor_base *base, uint8_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 1U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_BASIC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_write(self, PMC_REG_HALT, value);
    return stepper_extension_finish(base, ret);
}

/* ---------------- 外部急停、GPIO 和软限位 ---------------- */

/* 外部急停参数属于 ROM 配置，运动过程中不修改，避免改变正在生效的安全策略。 */
static int stepper_safety_read_external_stop_enable(struct motor_base *base,
                                                    uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_EXT_STOP_ENABLE, &raw);
    if (ret == MOTOR_OK && raw > 3U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_write_external_stop_enable(struct motor_base *base,
                                                     uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 3U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_EXT_STOP_ENABLE, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_read_external_stop_trigger(struct motor_base *base,
                                                     uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_EXT_STOP_TRIGGER, &raw);
    if (ret == MOTOR_OK && raw > 3U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_write_external_stop_trigger(struct motor_base *base,
                                                      uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 3U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_EXT_STOP_TRIGGER, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_read_debounce(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_STOP_DEBOUNCE, &raw);
    if (ret == MOTOR_OK && raw > 200U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_write_debounce(struct motor_base *base, uint8_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 200U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_STOP_DEBOUNCE, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_read_controller_status(
    struct motor_base *base,
    struct motor_stepper_controller_status *status)
{
    struct motor_stepper *self;
    struct motor_stepper_controller_status next;
    uint16_t raw_mode = 0U;
    uint32_t mode;
    int ret;

    if (status == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    memset(&next, 0, sizeof(next));
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;

    ret = stepper_read(self, PMC_REG_ERROR, &next.alarm_status);
    if (ret == MOTOR_OK) ret = stepper_read(self, PMC_REG_STATE,
                                             &next.controller_state);
    if (ret == MOTOR_OK) ret = stepper_read(self, PMC_REG_ENABLE,
                                             &next.enable_value);
    if (ret == MOTOR_OK) ret = stepper_read(self, PMC_REG_MODE, &raw_mode);
    if (ret == MOTOR_OK) {
        mode = raw_mode;
        if (mode == MOTOR_STEPPER_MODE_PP || mode == MOTOR_STEPPER_MODE_PV) {
            /* PP/PV 状态字只在对应模式下有定义；其它模式返回零但不解释其含义。 */
            ret = stepper_read(self, PMC_REG_PROFILE_STATUS,
                               &next.profile_status);
        }
    }

    if (ret == MOTOR_OK) {
        self->cached_controller_state = next.controller_state;
        self->cached_alarm_status = next.alarm_status;
        self->cached_enable_value = next.enable_value;
        self->controller_cache_valid_fields =
            MOTOR_STEPPER_CACHE_VALID_CONTROLLER_STATE |
            MOTOR_STEPPER_CACHE_VALID_ALARM_STATUS |
            MOTOR_STEPPER_CACHE_VALID_ENABLE_VALUE;
        if (mode == MOTOR_STEPPER_MODE_PP || mode == MOTOR_STEPPER_MODE_PV) {
            self->cached_profile_status = next.profile_status;
            self->controller_cache_valid_fields |=
                MOTOR_STEPPER_CACHE_VALID_PROFILE_STATUS;
        } else {
            self->controller_cache_valid_fields &=
                ~MOTOR_STEPPER_CACHE_VALID_PROFILE_STATUS;
        }
        *status = next;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_safety_clear_controller_status(struct motor_base *base,
                                                  uint16_t mask)
{
    struct motor_stepper *self;
    int ret;

    if (mask == 0U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SAFETY, &self);
    if (ret != MOTOR_OK) return ret;

    /* 手册明确的清除语义位于错误状态寄存器；不猜测只读状态寄存器的写法。 */
    ret = stepper_write(self, PMC_REG_ERROR, mask);
    if (ret == MOTOR_OK &&
        (self->controller_cache_valid_fields &
         MOTOR_STEPPER_CACHE_VALID_ALARM_STATUS) != 0U) {
        self->cached_alarm_status &= (uint16_t)~mask;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_gpio_read_direction(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_GPIO, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_GPIO_DIRECTION, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_gpio_write_direction(struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    if ((value & (uint16_t)~PMC_GPIO_DIRECTION_WRITABLE_MASK) != 0U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_GPIO, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_GPIO_DIRECTION, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_gpio_read_configuration(struct motor_base *base,
                                           uint32_t *value)
{
    struct motor_stepper *self;
    uint32_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_GPIO, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_u32(self, &s_pmc_gpio_configuration, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_gpio_write_configuration(struct motor_base *base,
                                            uint32_t value)
{
    struct motor_stepper *self;
    int ret;

    /* 手册的范围描述与最高 GPIO 位定义不一致，故不擅自截断高位。 */
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_GPIO, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) {
        ret = stepper_write_u32(self, &s_pmc_gpio_configuration, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_gpio_read_value(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_GPIO, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_GPIO_VALUE, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_gpio_write_value(struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_GPIO, &self);

    if (ret != MOTOR_OK) return ret;
    /* GPIO 值是 RAM 输出，允许在设备空闲/运行时写入；输入位由设备忽略。 */
    ret = stepper_write(self, PMC_REG_GPIO_VALUE, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_limit_read_enable(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_LIMIT, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_LIMIT_ENABLE, &raw);
    if (ret == MOTOR_OK && raw > 3U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_limit_write_enable(struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 3U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_LIMIT, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_LIMIT_ENABLE, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_limit_read_upper(struct motor_base *base, int32_t *value)
{
    struct motor_stepper *self;
    int32_t raw = 0;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_LIMIT, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_limit_upper, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_limit_write_upper(struct motor_base *base, int32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_LIMIT, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_limit_upper, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_limit_read_lower(struct motor_base *base, int32_t *value)
{
    struct motor_stepper *self;
    int32_t raw = 0;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_LIMIT, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_limit_lower, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_limit_write_lower(struct motor_base *base, int32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_LIMIT, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_limit_lower, value);
    return stepper_extension_finish(base, ret);
}


/* ---------------- 闭环参数与 PP/PV 扩展 ---------------- */

static int stepper_check_encoder_resolution(const struct motor_stepper *self,
                                            uint16_t value)
{
    static const uint16_t incremental_values[] = {
        200U, 400U, 500U, 600U, 800U, 1000U,
        1200U, 1600U, 2000U, 4000U
    };
    size_t i;

    switch (self->config.feedback_type) {
    case MOTOR_STEPPER_FEEDBACK_NONE:
        return MOTOR_ERR_NOT_IMPLEMENTED;
    case MOTOR_STEPPER_FEEDBACK_ABSOLUTE_SINGLE_TURN:
    case MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN:
        /* 手册给出的绝对式反馈分辨率为 14；不同掉电语义不由此推断。 */
        return value == 14U ? MOTOR_OK : MOTOR_ERR_RANGE;
    case MOTOR_STEPPER_FEEDBACK_INCREMENTAL:
        for (i = 0U; i < sizeof(incremental_values) / sizeof(incremental_values[0]); ++i) {
            if (value == incremental_values[i]) {
                return MOTOR_OK;
            }
        }
        return MOTOR_ERR_RANGE;
    default:
        return MOTOR_ERR_INVALID;
    }
}

static int stepper_closed_loop_read_u16(struct motor_base *base,
                                        uint16_t reg,
                                        uint16_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                  &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_read(self, reg, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_write_u16(struct motor_base *base,
                                         uint16_t reg,
                                         uint16_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_require_offline(self);
    }
    if (ret == MOTOR_OK) {
        ret = stepper_write(self, reg, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_read_u8(struct motor_base *base,
                                       uint16_t reg,
                                       uint8_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                  &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_read_u8(self, reg, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_write_u8(struct motor_base *base,
                                        uint16_t reg,
                                        uint8_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_require_offline(self);
    }
    if (ret == MOTOR_OK) {
        ret = stepper_write_u8(self, reg, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_read_encoder_resolution(
    struct motor_base *base, uint16_t *value)
{
    return stepper_closed_loop_read_u16(base, PMC_REG_ENCODER_RESOLUTION, value);
}

static int stepper_closed_loop_write_encoder_resolution(
    struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_check_encoder_resolution(self, value);
    }
    if (ret == MOTOR_OK) {
        ret = stepper_require_offline(self);
    }
    if (ret == MOTOR_OK) {
        ret = stepper_write(self, PMC_REG_ENCODER_RESOLUTION, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_read_kp(struct motor_base *base, uint8_t *value)
{
    return stepper_closed_loop_read_u8(base, PMC_REG_KP, value);
}

static int stepper_closed_loop_write_kp(struct motor_base *base, uint8_t value)
{
    if (value == 0U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u8(base, PMC_REG_KP, value);
}

static int stepper_closed_loop_read_ki(struct motor_base *base, uint8_t *value)
{
    return stepper_closed_loop_read_u8(base, PMC_REG_KI, value);
}

static int stepper_closed_loop_write_ki(struct motor_base *base, uint8_t value)
{
    if (value == 0U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u8(base, PMC_REG_KI, value);
}

static int stepper_closed_loop_read_kd(struct motor_base *base, uint8_t *value)
{
    return stepper_closed_loop_read_u8(base, PMC_REG_KD, value);
}

static int stepper_closed_loop_write_kd(struct motor_base *base, uint8_t value)
{
    if (value == 0U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u8(base, PMC_REG_KD, value);
}

static int stepper_closed_loop_read_prefilter(struct motor_base *base,
                                              uint8_t *value)
{
    return stepper_closed_loop_read_u8(base, PMC_REG_PREFILTER, value);
}

static int stepper_closed_loop_write_prefilter(struct motor_base *base,
                                               uint8_t value)
{
    if (value == 0U || value > 128U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u8(base, PMC_REG_PREFILTER, value);
}

/*
 * 手册把 0x605B 标为 U32，但下一项 0x605C 又被定义为堵转长度 U16，
 * 两者在当前地址表中发生重叠。为避免误写堵转参数，先不伪造 32 位访问；
 * 待实机或厂家确认地址后再开放该接口。调用不会发送 Modbus 帧。
 */
static int stepper_closed_loop_read_postfilter(struct motor_base *base,
                                               uint32_t *value)
{
    struct motor_stepper *self;
    int ret;

    if (value == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                  &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_write_postfilter(struct motor_base *base,
                                                uint32_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value == 0U || value > UINT16_MAX) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                  &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_read_stall_length(struct motor_base *base,
                                                 uint16_t *value)
{
    return stepper_closed_loop_read_u16(base, PMC_REG_STALL_LENGTH, value);
}

static int stepper_closed_loop_write_stall_length(struct motor_base *base,
                                                  uint16_t value)
{
    if (value == 0U || value > 255U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u16(base, PMC_REG_STALL_LENGTH, value);
}

static int stepper_closed_loop_read_torque_loop(struct motor_base *base,
                                                uint8_t *value)
{
    return stepper_closed_loop_read_u8(base, PMC_REG_TORQUE_LOOP, value);
}

static int stepper_closed_loop_write_torque_loop(struct motor_base *base,
                                                 uint8_t value)
{
    if (value > 1U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u8(base, PMC_REG_TORQUE_LOOP, value);
}

static int stepper_closed_loop_read_auto_powerdown(struct motor_base *base,
                                                   uint8_t *value)
{
    return stepper_closed_loop_read_u8(base, PMC_REG_AUTO_POWERDOWN, value);
}

static int stepper_closed_loop_write_auto_powerdown(struct motor_base *base,
                                                    uint8_t value)
{
    if (value > 1U) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    return stepper_closed_loop_write_u8(base, PMC_REG_AUTO_POWERDOWN, value);
}

static int stepper_closed_loop_read_encoder_position(
    struct motor_base *base, int32_t *position)
{
    struct motor_stepper *self;
    int ret;

    if (position == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                  &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_read_s32(self, &s_pmc_encoder_position, position);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_closed_loop_read_realtime_speed(
    struct motor_base *base, int32_t *speed)
{
    struct motor_stepper *self;
    int ret;

    if (speed == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_CLOSED_LOOP,
                                  &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_closed_loop(self);
    if (ret == MOTOR_OK) {
        ret = stepper_read_s32(self, &s_pmc_realtime_speed, speed);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_read_u32(struct motor_base *base,
                                    const struct motor_register32 *map,
                                    uint32_t *value)
{
    struct motor_stepper *self;
    uint32_t mode;
    int ret;

    if (value == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE, &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_read_u32(self, map, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_write_u32(struct motor_base *base,
                                     const struct motor_register32 *map,
                                     uint32_t value)
{
    struct motor_stepper *self;
    uint32_t mode;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_write_u32(self, map, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_read_s32(struct motor_base *base,
                                    const struct motor_register32 *map,
                                    int32_t *value)
{
    struct motor_stepper *self;
    uint32_t mode;
    int ret;

    if (value == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE, &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_read_s32(self, map, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_read_acceleration(struct motor_base *base,
                                             uint32_t *value)
{
    return stepper_profile_read_u32(base, &s_pmc_profile_acceleration, value);
}

static int stepper_profile_write_acceleration(struct motor_base *base,
                                              uint32_t value)
{
    return stepper_profile_write_u32(base, &s_pmc_profile_acceleration, value);
}

static int stepper_profile_read_deceleration(struct motor_base *base,
                                             uint32_t *value)
{
    return stepper_profile_read_u32(base, &s_pmc_profile_deceleration, value);
}

static int stepper_profile_write_deceleration(struct motor_base *base,
                                              uint32_t value)
{
    return stepper_profile_write_u32(base, &s_pmc_profile_deceleration, value);
}

static int stepper_profile_read_start_speed(struct motor_base *base,
                                            uint32_t *value)
{
    return stepper_profile_read_u32(base, &s_pmc_profile_start_speed, value);
}

static int stepper_profile_write_start_speed(struct motor_base *base,
                                             uint32_t value)
{
    return stepper_profile_write_u32(base, &s_pmc_profile_start_speed, value);
}

static int stepper_profile_read_stop_speed(struct motor_base *base,
                                           uint32_t *value)
{
    return stepper_profile_read_u32(base, &s_pmc_profile_stop_speed, value);
}

static int stepper_profile_write_stop_speed(struct motor_base *base,
                                            uint32_t value)
{
    return stepper_profile_write_u32(base, &s_pmc_profile_stop_speed, value);
}

static int stepper_profile_read_velocity(struct motor_base *base,
                                         int32_t *value)
{
    return stepper_profile_read_s32(base, &s_pmc_profile_velocity, value);
}

static int stepper_profile_write_velocity(struct motor_base *base,
                                          int32_t value)
{
    struct motor_stepper *self;
    uint32_t mode;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK &&
        mode != MOTOR_STEPPER_MODE_PP && mode != MOTOR_STEPPER_MODE_PV) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK &&
        (value < -300000 || (value > -150 && value < 150) || value > 300000)) {
        /* 手册规定运行速度范围为 -300000..-150 或 150..300000。 */
        ret = MOTOR_ERR_RANGE;
    }
    if (ret == MOTOR_OK) {
        ret = stepper_write_s32(self, &s_pmc_profile_velocity, value);
    }
    if (ret == MOTOR_OK) {
        self->cached_velocity = value;
        self->cache_valid_fields |= MOTOR_CACHE_VALID_VELOCITY;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_read_target_position(struct motor_base *base,
                                                int32_t *value)
{
    struct motor_stepper *self;
    uint32_t mode;
    int ret;

    if (value == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE, &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK && mode != MOTOR_STEPPER_MODE_PP) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = stepper_read_s32(self, &s_pmc_profile_position, value);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_write_target_position(struct motor_base *base,
                                                 int32_t value)
{
    struct motor_stepper *self;
    uint32_t mode;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK && mode != MOTOR_STEPPER_MODE_PP) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = stepper_write_s32(self, &s_pmc_profile_position, value);
    }
    return stepper_extension_finish(base, ret);
}

#define PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT  ((uint16_t)(1U << 4))
#define PMC_PROFILE_CONTROL_IMMEDIATE_BIT     ((uint16_t)(1U << 5))
#define PMC_PROFILE_CONTROL_ABSOLUTE_BIT      ((uint16_t)(1U << 6))
#define PMC_PROFILE_CONTROL_KEEP_SPEED_BIT   ((uint16_t)(1U << 9))
#define PMC_PROFILE_STATUS_TARGET_REACHED_BIT  ((uint16_t)(1U << 10))
#define PMC_PROFILE_CONTROL_HALT_BIT         ((uint16_t)(1U << 8))
#define PMC_PROFILE_STATUS_TARGET_ACK_BIT    ((uint16_t)(1U << 12))

static void stepper_decode_profile_control(
    uint16_t raw, struct motor_stepper_profile_control *control)
{
    memset(control, 0, sizeof(*control));
    control->new_setpoint = (raw & PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT) != 0U;
    control->immediate = (raw & PMC_PROFILE_CONTROL_IMMEDIATE_BIT) != 0U;
    /* bit6=0 表示相对，bit6=1 表示绝对。 */
    control->relative = (raw & PMC_PROFILE_CONTROL_ABSOLUTE_BIT) == 0U;
    control->halt = (raw & PMC_PROFILE_CONTROL_HALT_BIT) != 0U;
    control->keep_final_speed =
        (raw & PMC_PROFILE_CONTROL_KEEP_SPEED_BIT) != 0U;
}

static uint16_t stepper_encode_profile_control(
    uint16_t raw, const struct motor_stepper_profile_control *control)
{
    const uint16_t mask = PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT |
                          PMC_PROFILE_CONTROL_IMMEDIATE_BIT |
                          PMC_PROFILE_CONTROL_ABSOLUTE_BIT |
                          PMC_PROFILE_CONTROL_KEEP_SPEED_BIT |
                          PMC_PROFILE_CONTROL_HALT_BIT;

    raw &= (uint16_t)~mask;
    if (control->new_setpoint) raw |= PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT;
    if (control->immediate) raw |= PMC_PROFILE_CONTROL_IMMEDIATE_BIT;
    if (!control->relative) raw |= PMC_PROFILE_CONTROL_ABSOLUTE_BIT;
    if (control->keep_final_speed) raw |= PMC_PROFILE_CONTROL_KEEP_SPEED_BIT;
    if (control->halt) raw |= PMC_PROFILE_CONTROL_HALT_BIT;
    return raw;
}

static int stepper_profile_read_control(
    struct motor_base *base, struct motor_stepper_profile_control *control)
{
    struct motor_stepper *self;
    uint32_t mode;
    uint16_t raw;
    int ret;

    if (control == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE, &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_read(self, PMC_REG_PROFILE_CONTROL, &raw);
    }
    if (ret == MOTOR_OK) {
        stepper_decode_profile_control(raw, control);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_write_control(
    struct motor_base *base,
    const struct motor_stepper_profile_control *control)
{
    struct motor_stepper *self;
    uint32_t mode;
    uint16_t raw;
    int ret;

    if (control == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE, &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK && mode == MOTOR_STEPPER_MODE_PP && control->halt) {
        /* 手册仅在 PV 模式定义 bit8 Halt，PP 模式不能伪造该语义。 */
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = stepper_read(self, PMC_REG_PROFILE_CONTROL, &raw);
    }
    if (ret == MOTOR_OK) {
        uint16_t previous = raw;
        raw = stepper_encode_profile_control(raw, control);
        ret = stepper_write(self, PMC_REG_PROFILE_CONTROL, raw);
        if (ret == MOTOR_OK && mode == MOTOR_STEPPER_MODE_PP &&
            (previous & PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT) == 0U &&
            (raw & PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT) != 0U) {
            self->base.motion_requested = true;
        } else if (ret == MOTOR_OK && mode == MOTOR_STEPPER_MODE_PV) {
            bool was_halted = (previous & PMC_PROFILE_CONTROL_HALT_BIT) != 0U;
            bool is_halted = (raw & PMC_PROFILE_CONTROL_HALT_BIT) != 0U;
            if (was_halted && !is_halted) {
                self->base.motion_requested = true;
            } else if (!was_halted && is_halted) {
                self->base.motion_requested = false;
            }
        }
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_read_status(
    struct motor_base *base, struct motor_stepper_profile_status *status)
{
    struct motor_stepper *self;
    uint32_t mode;
    struct motor_stepper_profile_status next;
    uint16_t raw;
    int ret;

    if (status == NULL) {
        return stepper_extension_error(base, MOTOR_ERR_INVALID);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE, &self);
    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK) {
        ret = stepper_read(self, PMC_REG_PROFILE_STATUS, &raw);
    }
    if (ret == MOTOR_OK) {
        memset(&next, 0, sizeof(next));
        next.raw = raw;
        /* PP 状态字 bit10 表示到位；PV 模式不使用公共到位语义。 */
        if (mode == MOTOR_STEPPER_MODE_PP) {
            next.target_reached =
                (raw & PMC_PROFILE_STATUS_TARGET_REACHED_BIT) != 0U;
            /* 手册正文定义 bit12 为目标确认；图示中的 bit2 与正文矛盾。 */
            next.target_acknowledged =
                (raw & PMC_PROFILE_STATUS_TARGET_ACK_BIT) != 0U;
        }
        *status = next;
        self->cached_profile_status = raw;
        self->controller_cache_valid_fields |=
            MOTOR_STEPPER_CACHE_VALID_PROFILE_STATUS;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_start(struct motor_base *base,
                                 bool immediate,
                                 bool relative)
{
    struct motor_stepper *self;
    uint32_t mode;
    uint16_t raw;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK && mode != MOTOR_STEPPER_MODE_PP) {
        /* PV 的启动由 Halt 位 1->0 控制，不适用 PP 新任务触发接口。 */
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = stepper_read(self, PMC_REG_PROFILE_CONTROL, &raw);
    }
    if (ret == MOTOR_OK) {
        bool was_setpoint =
            (raw & PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT) != 0U;
        raw &= (uint16_t)~PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT;
        if (immediate) raw |= PMC_PROFILE_CONTROL_IMMEDIATE_BIT;
        else raw &= (uint16_t)~PMC_PROFILE_CONTROL_IMMEDIATE_BIT;
        if (relative) raw &= (uint16_t)~PMC_PROFILE_CONTROL_ABSOLUTE_BIT;
        else raw |= PMC_PROFILE_CONTROL_ABSOLUTE_BIT;
        if (was_setpoint) {
            /* 已置位时先清零，确保下次写 1 形成手册要求的上升沿。 */
            ret = stepper_write(self, PMC_REG_PROFILE_CONTROL, raw);
        }
        if (ret == MOTOR_OK) {
            raw |= PMC_PROFILE_CONTROL_NEW_SETPOINT_BIT;
            ret = stepper_write(self, PMC_REG_PROFILE_CONTROL, raw);
        }
    }
    if (ret == MOTOR_OK) {
        self->base.motion_requested = true;
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_profile_halt(struct motor_base *base)
{
    struct motor_stepper *self;
    uint32_t mode;
    uint16_t raw;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_PROFILE,
                                      &self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_require_profile_mode(self, &mode);
    if (ret == MOTOR_OK && mode != MOTOR_STEPPER_MODE_PV) {
        ret = MOTOR_ERR_NOT_IMPLEMENTED;
    }
    if (ret == MOTOR_OK) {
        ret = stepper_read(self, PMC_REG_PROFILE_CONTROL, &raw);
    }
    if (ret == MOTOR_OK) {
        raw |= PMC_PROFILE_CONTROL_HALT_BIT;
        ret = stepper_write(self, PMC_REG_PROFILE_CONTROL, raw);
    }
    if (ret == MOTOR_OK) {
        self->base.motion_requested = false;
    }
    return stepper_extension_finish(base, ret);
}

/* ---------------- 模拟量定位扩展 ---------------- */

/* 模拟量配置属于 ROM 参数：设备必须空闲、禁用，且先关闭模拟定位。 */
static int stepper_analog_require_configurable(struct motor_stepper *self)
{
    uint16_t enabled = 0U;
    int ret = stepper_require_offline(self);

    if (ret != MOTOR_OK) {
        return ret;
    }
    ret = stepper_read(self, PMC_REG_ANALOG_ENABLE, &enabled);
    if (ret != MOTOR_OK) {
        return ret;
    }
    if (enabled > 1U) {
        return MOTOR_ERR_PROTOCOL;
    }
    return enabled == 0U ? MOTOR_OK : MOTOR_ERR_BUSY;
}

static int stepper_analog_read_u16(struct motor_base *base, uint16_t reg,
                                   uint16_t maximum, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, reg, &raw);
    if (ret == MOTOR_OK && raw > maximum) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_write_u16(struct motor_base *base, uint16_t reg,
                                    uint16_t maximum, uint16_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > maximum) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_analog_require_configurable(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, reg, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_read_enable(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_ANALOG_ENABLE, &raw);
    if (ret == MOTOR_OK && raw > 1U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_write_enable(struct motor_base *base, uint8_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 1U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_ANALOG_ENABLE, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_read_start_ad(struct motor_base *base, uint16_t *value)
{
    return stepper_analog_read_u16(base, PMC_REG_ANALOG_START, 4096U, value);
}
static int stepper_analog_write_start_ad(struct motor_base *base, uint16_t value)
{
    return stepper_analog_write_u16(base, PMC_REG_ANALOG_START, 4096U, value);
}
static int stepper_analog_read_interval(struct motor_base *base, uint16_t *value)
{
    return stepper_analog_read_u16(base, PMC_REG_ANALOG_INTERVAL, UINT16_MAX, value);
}
static int stepper_analog_write_interval(struct motor_base *base, uint16_t value)
{
    return stepper_analog_write_u16(base, PMC_REG_ANALOG_INTERVAL, UINT16_MAX, value);
}
static int stepper_analog_read_trigger(struct motor_base *base, uint16_t *value)
{
    return stepper_analog_read_u16(base, PMC_REG_ANALOG_TRIGGER, UINT16_MAX, value);
}
static int stepper_analog_write_trigger(struct motor_base *base, uint16_t value)
{
    return stepper_analog_write_u16(base, PMC_REG_ANALOG_TRIGGER, UINT16_MAX, value);
}

static int stepper_analog_read_min_position(struct motor_base *base, int32_t *value)
{
    struct motor_stepper *self;
    int32_t raw = 0;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_analog_min_position, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_write_min_position(struct motor_base *base, int32_t value)
{
    struct motor_stepper *self;
    int32_t maximum = 0;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_analog_require_configurable(self);
    if (ret == MOTOR_OK) {
        ret = stepper_read_s32(self, &s_pmc_analog_max_position, &maximum);
    }
    if (ret == MOTOR_OK && value > maximum) ret = MOTOR_ERR_RANGE;
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_analog_min_position, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_read_max_position(struct motor_base *base, int32_t *value)
{
    struct motor_stepper *self;
    int32_t raw = 0;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_s32(self, &s_pmc_analog_max_position, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_write_max_position(struct motor_base *base, int32_t value)
{
    struct motor_stepper *self;
    int32_t minimum = 0;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_ANALOG, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_analog_require_configurable(self);
    if (ret == MOTOR_OK) {
        ret = stepper_read_s32(self, &s_pmc_analog_min_position, &minimum);
    }
    if (ret == MOTOR_OK && minimum > value) ret = MOTOR_ERR_RANGE;
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_analog_max_position, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_analog_read_adc(struct motor_base *base, uint16_t *value)
{
    /* 手册虽把 0x609C 标为 RW，但这是 ADC 反馈，本驱动只提供读取。 */
    return stepper_analog_read_u16(base, PMC_REG_ANALOG_VALUE, 4095U, value);
}

/* ---------------- 多机同步定位扩展 ---------------- */

static int stepper_sync_require_position_mode(struct motor_stepper *self)
{
    uint32_t mode = 0U;
    int ret = stepper_get_current_mode(self, &mode);

    if (ret != MOTOR_OK) return ret;
    if (!stepper_mode_is_valid(mode)) return MOTOR_ERR_PROTOCOL;
    return mode == MOTOR_STEPPER_MODE_POSITION ? MOTOR_OK :
           MOTOR_ERR_NOT_IMPLEMENTED;
}

static int stepper_sync_write_speed(struct motor_base *base, int32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYNC, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_sync_require_position_mode(self);
    if (ret == MOTOR_OK) ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_sync_speed, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_sync_write_position(struct motor_base *base, int32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYNC, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_sync_require_position_mode(self);
    if (ret == MOTOR_OK) ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write_s32(self, &s_pmc_sync_position, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_sync_trigger(struct motor_base *base, uint8_t group_id)
{
    struct motor_stepper *self;
    uint16_t command;
    int ret;

    ret = stepper_check_node_or_group_id(group_id);
    if (ret != MOTOR_OK) return stepper_extension_error(base, ret);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_SYNC, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_sync_require_position_mode(self);
    if (ret == MOTOR_OK) {
        /* 0x6047/0x6049 是各节点预设值；0x0000 广播不会返回执行确认。 */
        command = (uint16_t)(((uint16_t)group_id << 8) | UINT16_C(0x000A));
        ret = stepper_map_bus_error(modbus_bus_broadcast_write_register(
            self->endpoint.bus, 0U, command));
    }
    return stepper_extension_finish(base, ret);
}

/* ---------------- 回零配置与状态 ---------------- */

static int stepper_home_read_u32(struct motor_base *base,
                                 const struct motor_register32 *map,
                                 uint32_t *value)
{
    struct motor_stepper *self;
    uint32_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_HOME, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read_u32(self, map, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_home_write_u32(struct motor_base *base,
                                  const struct motor_register32 *map,
                                  uint32_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_HOME, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write_u32(self, map, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_home_read_speed(struct motor_base *base, uint32_t *value)
{
    return stepper_home_read_u32(base, &s_pmc_home_speed, value);
}
static int stepper_home_write_speed(struct motor_base *base, uint32_t value)
{
    return stepper_home_write_u32(base, &s_pmc_home_speed, value);
}
static int stepper_home_read_distance(struct motor_base *base, uint32_t *value)
{
    return stepper_home_read_u32(base, &s_pmc_home_distance, value);
}
static int stepper_home_write_distance(struct motor_base *base, uint32_t value)
{
    return stepper_home_write_u32(base, &s_pmc_home_distance, value);
}

static int stepper_home_read_status(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_HOME, &self);
    if (ret != MOTOR_OK) return ret;
    /* 0x6001 表格写 U8，但回零位定义为 bit8，故读取完整 16 位。 */
    ret = stepper_read(self, PMC_REG_STATE, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_home_start(struct motor_base *base)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_HOME, &self);

    if (ret != MOTOR_OK) return ret;
    /* 手册没有给出明确的软件启动寄存器，禁止猜测并发送控制帧。 */
    return stepper_extension_finish(base, MOTOR_ERR_NOT_IMPLEMENTED);
}

/* ---------------- 离线程序 ---------------- */

static int stepper_offline_read_count_locked(struct motor_stepper *self,
                                             uint16_t *value)
{
    return stepper_read(self, PMC_REG_OFFLINE_COUNT, value);
}

static int stepper_offline_read_pointer_locked(struct motor_stepper *self,
                                               uint16_t *value)
{
    return stepper_read(self, PMC_REG_OFFLINE_POINTER, value);
}

static int stepper_offline_read_count(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_offline_read_count_locked(self, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_write_count(struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_OFFLINE_COUNT, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_read_pointer(struct motor_base *base, uint16_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_offline_read_pointer_locked(self, &raw);
    if (ret == MOTOR_OK) *value = raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_write_pointer(struct motor_base *base, uint16_t value)
{
    struct motor_stepper *self;
    uint16_t count = 0U;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) ret = stepper_offline_read_count_locked(self, &count);
    if (ret == MOTOR_OK && (count == 0U || value >= count)) ret = MOTOR_ERR_RANGE;
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_OFFLINE_POINTER, value);
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_get_current_instruction_index(
    struct motor_stepper *self, uint16_t *pointer)
{
    uint16_t count = 0U;
    int ret = stepper_offline_read_count_locked(self, &count);

    if (ret == MOTOR_OK) ret = stepper_offline_read_pointer_locked(self, pointer);
    if (ret == MOTOR_OK && (count == 0U || *pointer >= count)) {
        ret = MOTOR_ERR_PROTOCOL;
    }
    return ret;
}

static int stepper_offline_read_instruction(
    struct motor_base *base, struct motor_stepper_offline_instruction *instruction)
{
    struct motor_stepper *self;
    struct motor_stepper_offline_instruction next;
    uint16_t pointer = 0U;
    uint16_t words[2] = {0U, 0U};
    int ret;

    if (instruction == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_offline_get_current_instruction_index(self, &pointer);
    if (ret == MOTOR_OK) {
        ret = stepper_map_bus_error(modbus_bus_read_holding(
            self->endpoint.bus, self->endpoint.slave_id,
            PMC_REG_OFFLINE_INSTRUCTION, words, 2U));
    }
    if (ret == MOTOR_OK) {
        next.parameter = (int32_t)words[0];
        next.function = (uint16_t)(words[1] & UINT16_C(0x00FF));
        next.options = (uint16_t)(words[1] >> 8);
        *instruction = next;
    }
    (void)pointer;
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_write_instruction(
    struct motor_base *base, const struct motor_stepper_offline_instruction *instruction)
{
    struct motor_stepper *self;
    uint16_t pointer = 0U;
    uint16_t words[2];
    int ret;

    if (instruction == NULL || instruction->function > UINT8_MAX ||
        instruction->options > UINT8_MAX || instruction->parameter < 0 ||
        instruction->parameter > (int32_t)UINT16_MAX) {
        return stepper_extension_error(base, MOTOR_ERR_RANGE);
    }
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) {
        ret = stepper_offline_get_current_instruction_index(self, &pointer);
    }
    if (ret == MOTOR_OK) {
        words[0] = (uint16_t)instruction->parameter;
        words[1] = (uint16_t)((instruction->options << 8) | instruction->function);
        ret = stepper_map_bus_error(modbus_bus_write_registers(
            self->endpoint.bus, self->endpoint.slave_id,
            PMC_REG_OFFLINE_INSTRUCTION, words, 2U));
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_save(struct motor_base *base)
{
    struct motor_stepper *self;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_offline(self);
    if (ret == MOTOR_OK) {
        /* 手册明确要求先保存离线指令，再配合掉电保存指令写入对象字典。 */
        ret = stepper_write(self, PMC_REG_OFFLINE_SAVE, 1U);
    }
    if (ret == MOTOR_OK) {
        /* 0x200F 的命令 2 为保存对象字典，确保离线程序写入非易失存储。 */
        ret = stepper_write(self, PMC_REG_SAVE, 2U);
    }
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_test_run(struct motor_base *base)
{
    struct motor_stepper *self;
    uint16_t pointer = 0U;
    int ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);

    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_offline_get_current_instruction_index(self, &pointer);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_OFFLINE_TEST, 1U);
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_read_auto_enable(struct motor_base *base, uint8_t *value)
{
    struct motor_stepper *self;
    uint16_t raw = 0U;
    int ret;

    if (value == NULL) return stepper_extension_error(base, MOTOR_ERR_INVALID);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_read(self, PMC_REG_OFFLINE_ENABLE, &raw);
    if (ret == MOTOR_OK && raw > 1U) ret = MOTOR_ERR_PROTOCOL;
    if (ret == MOTOR_OK) *value = (uint8_t)raw;
    return stepper_extension_finish(base, ret);
}

static int stepper_offline_write_auto_enable(struct motor_base *base, uint8_t value)
{
    struct motor_stepper *self;
    int ret;

    if (value > 1U) return stepper_extension_error(base, MOTOR_ERR_RANGE);
    ret = stepper_extension_begin(base, MOTOR_STEPPER_FEATURE_OFFLINE, &self);
    if (ret != MOTOR_OK) return ret;
    ret = stepper_require_idle(self);
    if (ret == MOTOR_OK) ret = stepper_write(self, PMC_REG_OFFLINE_ENABLE, value);
    return stepper_extension_finish(base, ret);
}

static const struct motor_stepper_analog_ops s_stepper_analog_ops = {
    .read_enable = stepper_analog_read_enable,
    .write_enable = stepper_analog_write_enable,
    .read_start_ad = stepper_analog_read_start_ad,
    .write_start_ad = stepper_analog_write_start_ad,
    .read_interval = stepper_analog_read_interval,
    .write_interval = stepper_analog_write_interval,
    .read_trigger = stepper_analog_read_trigger,
    .write_trigger = stepper_analog_write_trigger,
    .read_min_position = stepper_analog_read_min_position,
    .write_min_position = stepper_analog_write_min_position,
    .read_max_position = stepper_analog_read_max_position,
    .write_max_position = stepper_analog_write_max_position,
    .read_adc = stepper_analog_read_adc
};

static const struct motor_stepper_sync_ops s_stepper_sync_ops = {
    .write_speed = stepper_sync_write_speed,
    .write_position = stepper_sync_write_position,
    .trigger = stepper_sync_trigger
};

static const struct motor_stepper_home_ops s_stepper_home_ops = {
    .read_speed = stepper_home_read_speed,
    .write_speed = stepper_home_write_speed,
    .read_distance = stepper_home_read_distance,
    .write_distance = stepper_home_write_distance,
    .read_status = stepper_home_read_status,
    .start = stepper_home_start
};

static const struct motor_stepper_offline_ops s_stepper_offline_ops = {
    .read_count = stepper_offline_read_count,
    .write_count = stepper_offline_write_count,
    .read_pointer = stepper_offline_read_pointer,
    .write_pointer = stepper_offline_write_pointer,
    .read_instruction = stepper_offline_read_instruction,
    .write_instruction = stepper_offline_write_instruction,
    .save = stepper_offline_save,
    .test_run = stepper_offline_test_run,
    .read_auto_enable = stepper_offline_read_auto_enable,
    .write_auto_enable = stepper_offline_write_auto_enable
};

static const struct motor_stepper_closed_loop_ops s_stepper_closed_loop_ops = {
    .read_encoder_resolution = stepper_closed_loop_read_encoder_resolution,
    .write_encoder_resolution = stepper_closed_loop_write_encoder_resolution,
    .read_kp = stepper_closed_loop_read_kp,
    .write_kp = stepper_closed_loop_write_kp,
    .read_ki = stepper_closed_loop_read_ki,
    .write_ki = stepper_closed_loop_write_ki,
    .read_kd = stepper_closed_loop_read_kd,
    .write_kd = stepper_closed_loop_write_kd,
    .read_prefilter = stepper_closed_loop_read_prefilter,
    .write_prefilter = stepper_closed_loop_write_prefilter,
    .read_postfilter = stepper_closed_loop_read_postfilter,
    .write_postfilter = stepper_closed_loop_write_postfilter,
    .read_stall_length = stepper_closed_loop_read_stall_length,
    .write_stall_length = stepper_closed_loop_write_stall_length,
    .read_torque_loop_enable = stepper_closed_loop_read_torque_loop,
    .write_torque_loop_enable = stepper_closed_loop_write_torque_loop,
    .read_auto_powerdown_save = stepper_closed_loop_read_auto_powerdown,
    .write_auto_powerdown_save = stepper_closed_loop_write_auto_powerdown,
    .read_encoder_position = stepper_closed_loop_read_encoder_position,
    .read_realtime_speed = stepper_closed_loop_read_realtime_speed
};

static const struct motor_stepper_profile_ops s_stepper_profile_ops = {
    .read_acceleration = stepper_profile_read_acceleration,
    .write_acceleration = stepper_profile_write_acceleration,
    .read_deceleration = stepper_profile_read_deceleration,
    .write_deceleration = stepper_profile_write_deceleration,
    .read_start_speed = stepper_profile_read_start_speed,
    .write_start_speed = stepper_profile_write_start_speed,
    .read_stop_speed = stepper_profile_read_stop_speed,
    .write_stop_speed = stepper_profile_write_stop_speed,
    .read_velocity = stepper_profile_read_velocity,
    .write_velocity = stepper_profile_write_velocity,
    .read_target_position = stepper_profile_read_target_position,
    .write_target_position = stepper_profile_write_target_position,
    .read_control = stepper_profile_read_control,
    .write_control = stepper_profile_write_control,
    .read_status = stepper_profile_read_status,
    .start = stepper_profile_start,
    .halt = stepper_profile_halt
};

static const struct motor_stepper_safety_ops s_stepper_safety_ops = {
    .read_external_stop_enable = stepper_safety_read_external_stop_enable,
    .write_external_stop_enable = stepper_safety_write_external_stop_enable,
    .read_external_stop_trigger = stepper_safety_read_external_stop_trigger,
    .write_external_stop_trigger = stepper_safety_write_external_stop_trigger,
    .read_debounce_ms = stepper_safety_read_debounce,
    .write_debounce_ms = stepper_safety_write_debounce,
    .read_controller_status = stepper_safety_read_controller_status,
    .clear_controller_status = stepper_safety_clear_controller_status
};

static const struct motor_stepper_gpio_ops s_stepper_gpio_ops = {
    .read_direction = stepper_gpio_read_direction,
    .write_direction = stepper_gpio_write_direction,
    .read_configuration = stepper_gpio_read_configuration,
    .write_configuration = stepper_gpio_write_configuration,
    .read_value = stepper_gpio_read_value,
    .write_value = stepper_gpio_write_value
};

static const struct motor_stepper_limit_ops s_stepper_limit_ops = {
    .read_enable = stepper_limit_read_enable,
    .write_enable = stepper_limit_write_enable,
    .read_upper = stepper_limit_read_upper,
    .write_upper = stepper_limit_write_upper,
    .read_lower = stepper_limit_read_lower,
    .write_lower = stepper_limit_write_lower
};

static const struct motor_stepper_system_ops s_stepper_system_ops = {
    .read_node_id = stepper_system_read_node_id,
    .write_node_id_offline = stepper_system_write_node_id_offline,
    .read_group_id = stepper_system_read_group_id,
    .write_group_id_offline = stepper_system_write_group_id_offline,
    .read_baudrate = stepper_system_read_baudrate,
    .write_baudrate_offline = stepper_system_write_baudrate_offline,
    .read_node_name = stepper_system_read_node_name,
    .read_hardware_version = stepper_system_read_hardware_version,
    .read_software_version = stepper_system_read_software_version,
    .save_object_dictionary = stepper_system_save,
    .restore_factory_settings = stepper_system_restore_factory,
    .enter_bootloader = stepper_system_enter_bootloader
};

static const struct motor_stepper_basic_ops s_stepper_basic_ops = {
    .read_microstep = stepper_basic_read_microstep,
    .write_microstep = stepper_basic_write_microstep,
    .read_phase_current = stepper_basic_read_phase_current,
    .write_phase_current = stepper_basic_write_phase_current,
    .read_motor_position = stepper_basic_read_motor_position,
    .write_motor_position = stepper_basic_write_motor_position,
    .read_stall_stop = stepper_basic_read_stall_stop,
    .write_stall_stop = stepper_basic_write_stall_stop,
    .read_stall_detection = stepper_basic_read_stall_detection,
    .write_stall_detection = stepper_basic_write_stall_detection,
    .read_current_decay = stepper_basic_read_current_decay,
    .write_current_decay = stepper_basic_write_current_decay,
    .read_terminate_motion = stepper_basic_read_terminate,
    .write_terminate_motion = stepper_basic_write_terminate
};

int motor_stepper_get_extension(
    struct motor_base *base,
    const struct motor_stepper_extension **extension)
{
    struct motor_stepper *self;
    int ret;

    if (extension == NULL) {
        return motor_base_store_result_for_extension(base, MOTOR_ERR_INVALID);
    }
    *extension = NULL;
    ret = motor_base_lock_for_extension(base);
    if (ret != MOTOR_OK) {
        return motor_base_store_result_for_extension(base, ret);
    }
    if (base->ops != &stepper_ops) {
        motor_base_unlock_for_extension(base);
        return motor_base_store_result_for_extension(base, MOTOR_ERR_INVALID);
    }
    self = container_of(base, struct motor_stepper, base);
    *extension = &self->extension;
    motor_base_unlock_for_extension(base);
    return motor_base_store_result_for_extension(base, MOTOR_OK);
}

/* 组装对象、硬件 profile、能力位和扩展 ops；不在此处发布全局句柄。 */
int motor_stepper_init(struct motor_stepper *motor,
                       const char *name,
                       const struct motor_modbus_endpoint *endpoint,
                       const struct motor_stepper_config *config)
{
    const struct motor_feedback_ops *feedback_ops;
    int ret;

    if (motor == NULL || name == NULL || endpoint == NULL ||
        endpoint->bus == NULL || config == NULL) {
        return MOTOR_ERR_INVALID;
    }
    /* 不得在活动对象上先改写端点、配置或扩展句柄。 */
    if (motor->base.is_constructed || motor->base.mutex != NULL) {
        return MOTOR_ERR_BUSY;
    }
    if (config->control_mode != MOTOR_STEPPER_CONTROL_OPEN_LOOP &&
        config->control_mode != MOTOR_STEPPER_CONTROL_CLOSED_LOOP) {
        return MOTOR_ERR_INVALID;
    }
    if (config->feedback_type < MOTOR_STEPPER_FEEDBACK_NONE ||
        config->feedback_type > MOTOR_STEPPER_FEEDBACK_ABSOLUTE_MULTI_TURN) {
        return MOTOR_ERR_INVALID;
    }
    if ((config->feature_mask & ~MOTOR_STEPPER_FEATURE_ALL) != 0U) {
        return MOTOR_ERR_INVALID;
    }
    if (!stepper_mode_is_valid(config->default_mode)) {
        return MOTOR_ERR_INVALID;
    }
    if (config->allowed_mode_mask != 0U &&
        (config->allowed_mode_mask & ~MOTOR_STEPPER_MODE_MASK_ALL) != 0U) {
        return MOTOR_ERR_INVALID;
    }
    if ((stepper_effective_allowed_mode_mask_value(config->allowed_mode_mask) &
         (UINT32_C(1) << config->default_mode)) == 0U) {
        return MOTOR_ERR_INVALID;
    }
    if (config->control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP &&
        config->feedback_type == MOTOR_STEPPER_FEEDBACK_NONE) {
        return MOTOR_ERR_INVALID;
    }
    if (config->control_mode == MOTOR_STEPPER_CONTROL_OPEN_LOOP &&
        (config->feature_mask & MOTOR_STEPPER_FEATURE_CLOSED_LOOP) != 0U) {
        return MOTOR_ERR_INVALID;
    }
    if (config->control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP &&
        (config->feature_mask & MOTOR_STEPPER_FEATURE_CLOSED_LOOP) == 0U) {
        return MOTOR_ERR_INVALID;
    }

    /* 开环控制不公开闭环反馈；闭环反馈类型由 Board 显式配置。 */
    feedback_ops = config->control_mode == MOTOR_STEPPER_CONTROL_CLOSED_LOOP ?
                   &stepper_feedback_closed_loop_ops :
                   &stepper_feedback_open_loop_ops;

    motor->endpoint = *endpoint;
    motor->config = *config;
    memset(&motor->extension, 0, sizeof(motor->extension));
    motor->cached_velocity = 0;
    motor->cached_position = 0;
    motor->cached_mode = 0;
    motor->cache_valid_fields = 0U;
    motor->cached_controller_state = 0U;
    motor->cached_alarm_status = 0U;
    motor->cached_profile_status = 0U;
    motor->cached_enable_value = 0U;
    motor->controller_cache_valid_fields = 0U;

    ret = motor_base_init(&motor->base, name, &stepper_ops,
                          &stepper_motion_ops, feedback_ops,
                          &stepper_config_ops);
    if (ret != MOTOR_OK) {
        return ret;
    }

    /*
     * 只发布当前 profile 已启用的扩展组。
     * 未启用的组保持 NULL，调用者不会误以为设备支持对应寄存器功能。
     * 每组扩展的功能位必须在配置中显式开启；未开启时保持 NULL。
     */
    motor->extension.system =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_SYSTEM) != 0U ?
        &s_stepper_system_ops : NULL;
    motor->extension.basic =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_BASIC) != 0U ?
        &s_stepper_basic_ops : NULL;
    motor->extension.safety =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_SAFETY) != 0U ?
        &s_stepper_safety_ops : NULL;
    motor->extension.gpio =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_GPIO) != 0U ?
        &s_stepper_gpio_ops : NULL;
    motor->extension.limit =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_LIMIT) != 0U ?
        &s_stepper_limit_ops : NULL;
    motor->extension.closed_loop =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_CLOSED_LOOP) != 0U ?
        &s_stepper_closed_loop_ops : NULL;
    motor->extension.profile =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_PROFILE) != 0U ?
        &s_stepper_profile_ops : NULL;
    motor->extension.analog =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_ANALOG) != 0U ?
        &s_stepper_analog_ops : NULL;
    motor->extension.sync =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_SYNC) != 0U ?
        &s_stepper_sync_ops : NULL;
    motor->extension.home =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_HOME) != 0U ?
        &s_stepper_home_ops : NULL;
    motor->extension.offline =
        (config->feature_mask & MOTOR_STEPPER_FEATURE_OFFLINE) != 0U ?
        &s_stepper_offline_ops : NULL;

    return MOTOR_OK;
}
