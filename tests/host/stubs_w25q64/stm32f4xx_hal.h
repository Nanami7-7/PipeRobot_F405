#ifndef TEST_W25Q64_STM32F4XX_HAL_H
#define TEST_W25Q64_STM32F4XX_HAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct { uint32_t unused; } SPI_TypeDef;
typedef struct { uint32_t unused; } GPIO_TypeDef;
typedef struct {
    uint32_t Mode;
    uint32_t Direction;
    uint32_t DataSize;
    uint32_t CLKPolarity;
    uint32_t CLKPhase;
    uint32_t NSS;
    uint32_t FirstBit;
    uint32_t TIMode;
    uint32_t CRCCalculation;
} SPI_InitTypeDef;
typedef struct {
    SPI_TypeDef *Instance;
    SPI_InitTypeDef Init;
    uint32_t ErrorCode;
} SPI_HandleTypeDef;

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET = 1U
} GPIO_PinState;

extern SPI_TypeDef test_spi2_instance;
#define SPI2 (&test_spi2_instance)
#define HAL_MAX_DELAY UINT32_MAX
#define HAL_SPI_ERROR_NONE 0U

#define SPI_MODE_MASTER 1U
#define SPI_DIRECTION_2LINES 2U
#define SPI_DATASIZE_8BIT 8U
#define SPI_POLARITY_HIGH 1U
#define SPI_PHASE_2EDGE 2U
#define SPI_NSS_SOFT 1U
#define SPI_FIRSTBIT_MSB 0U
#define SPI_TIMODE_DISABLE 0U
#define SPI_CRCCALCULATION_DISABLE 0U

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi,
                                          const uint8_t *tx,
                                          uint8_t *rx,
                                          uint16_t size,
                                          uint32_t timeout);
void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t delay_ms);

#ifdef __cplusplus
}
#endif

#endif /* TEST_W25Q64_STM32F4XX_HAL_H */
