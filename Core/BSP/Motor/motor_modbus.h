/**
 * @file    motor_modbus.h
 * @brief   电机 Modbus 32 位数据和寄存器字序辅助函数。
 *
 * 显式拆分高低 16 位，避免依赖 MCU 对齐方式、编译器布局和裸指针强制转换。
 */
#ifndef MOTOR_MODBUS_H
#define MOTOR_MODBUS_H

#include <stdint.h>

struct modbus_bus;

/*
 * Modbus 设备端点：总线对象和从站地址属于通信端点，
 * 不属于所有电机都必须具备的 motor_base 公共属性。
 */
struct motor_modbus_endpoint {
    struct modbus_bus *bus;
    uint8_t slave_id;
};

/*
 * 具体驱动缓存的有效性位。
 * 数值字段即使等于 0，也只有对应有效位被置位时才表示“已经从设备确认过”。
 */
#define MOTOR_CACHE_VALID_POSITION          (1UL << 0)
#define MOTOR_CACHE_VALID_VELOCITY          (1UL << 1)
#define MOTOR_CACHE_VALID_MODE              (1UL << 2)
#define MOTOR_CACHE_VALID_SPECIAL_FUNCTION  (1UL << 3)

/* 32 位寄存器映射显式记录高低字地址，避免依赖裸指针和 MCU 字节序。 */
struct motor_register32 {
    uint16_t high_reg;
    uint16_t low_reg;
};

/*
 * Modbus 寄存器按高字在前、低字在后的顺序组合 32 位无符号数。
 * 先组合无符号值，再由调用者决定是否按补码解释为有符号数。
 */
static inline uint32_t motor_modbus_u32_from_words(uint16_t high, uint16_t low)
{
    return ((uint32_t)high << 16) | (uint32_t)low;
}

static inline void motor_modbus_u32_to_words(uint32_t value,
                                              uint16_t *high,
                                              uint16_t *low)
{
    *high = (uint16_t)(value >> 16);
    *low = (uint16_t)(value & 0xffffU);
}

static inline int32_t motor_modbus_s32_from_words(uint16_t high, uint16_t low)
{
    return (int32_t)motor_modbus_u32_from_words(high, low);
}

static inline void motor_modbus_s32_to_words(int32_t value,
                                              uint16_t *high,
                                              uint16_t *low)
{
    motor_modbus_u32_to_words((uint32_t)value, high, low);
}

#endif /* MOTOR_MODBUS_H */
