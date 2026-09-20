#ifndef MOTOR_MODBUS_H
#define MOTOR_MODBUS_H

#include <stdint.h>

/* 32 位寄存器映射显式记录高低字地址，避免依赖裸指针和 MCU 字节序。 */
struct motor_register32 {
    uint16_t high_reg;
    uint16_t low_reg;
};

static inline int32_t motor_modbus_s32_from_words(uint16_t high, uint16_t low)
{
    uint32_t value = ((uint32_t)high << 16) | (uint32_t)low;
    return (int32_t)value;
}

static inline void motor_modbus_s32_to_words(int32_t value,
                                              uint16_t *high,
                                              uint16_t *low)
{
    uint32_t raw = (uint32_t)value;
    *high = (uint16_t)(raw >> 16);
    *low = (uint16_t)(raw & 0xffffU);
}

#endif /* MOTOR_MODBUS_H */
