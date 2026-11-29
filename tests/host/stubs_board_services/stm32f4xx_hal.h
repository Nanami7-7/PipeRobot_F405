#ifndef TEST_BOARD_SERVICES_STM32F4XX_HAL_H
#define TEST_BOARD_SERVICES_STM32F4XX_HAL_H

#include "../stubs/stm32f4xx_hal.h"

typedef struct {
    uint32_t unused;
} GPIO_TypeDef;

typedef struct {
    void *Instance;
    uint32_t unused;
} SPI_HandleTypeDef;

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET = 1U
} GPIO_PinState;

#define GPIOA ((GPIO_TypeDef *)(uintptr_t)0x40020000U)
#define GPIOB ((GPIO_TypeDef *)(uintptr_t)0x40020400U)
#define GPIOC ((GPIO_TypeDef *)(uintptr_t)0x40020800U)

#define GPIO_PIN_6  ((uint16_t)0x0040U)
#define GPIO_PIN_7  ((uint16_t)0x0080U)
#define GPIO_PIN_8  ((uint16_t)0x0100U)
#define GPIO_PIN_12 ((uint16_t)0x1000U)

void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state);
void HAL_Delay(uint32_t delay_ms);

#endif /* TEST_BOARD_SERVICES_STM32F4XX_HAL_H */
