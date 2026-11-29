#ifndef TEST_STM32F4XX_HAL_H
#define TEST_STM32F4XX_HAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U
} HAL_StatusTypeDef;

typedef enum {
    HAL_UART_RXEVENT_IDLE = 0x00U,
    HAL_UART_RXEVENT_HT = 0x01U,
    HAL_UART_RXEVENT_TC = 0x02U
} HAL_UART_RxEventTypeTypeDef;

typedef struct DMA_HandleTypeDef DMA_HandleTypeDef;
typedef struct UART_HandleTypeDef UART_HandleTypeDef;

typedef struct {
    uint32_t Mode;
} DMA_InitTypeDef;

struct DMA_HandleTypeDef {
    DMA_InitTypeDef Init;
    void *Parent;
};

struct UART_HandleTypeDef {
    void *Instance;
    DMA_HandleTypeDef *hdmarx;
    DMA_HandleTypeDef *hdmatx;
};

#define USART1 ((void *)(uintptr_t)0x40011000U)
#define USART2 ((void *)(uintptr_t)0x40004400U)
#define USART3 ((void *)(uintptr_t)0x40004800U)
#define UART4 ((void *)(uintptr_t)0x40004C00U)
#define UART5 ((void *)(uintptr_t)0x40005000U)
#define DMA_NORMAL 0U
#define DMA_IT_HT 0x00000001U

uint32_t __test_get_primask(void);
void __test_disable_irq(void);
void __test_enable_irq(void);
void __test_dmb(void);

#define __get_PRIMASK() __test_get_primask()
#define __disable_irq() __test_disable_irq()
#define __enable_irq() __test_enable_irq()
#define __DMB() __test_dmb()

#define __HAL_DMA_DISABLE_IT(handle, interrupt) \
    do { (void)(handle); (void)(interrupt); } while (0)
#define __HAL_UART_CLEAR_PEFLAG(handle) do { (void)(handle); } while (0)
#define __HAL_UART_CLEAR_FEFLAG(handle) do { (void)(handle); } while (0)
#define __HAL_UART_CLEAR_NEFLAG(handle) do { (void)(handle); } while (0)
#define __HAL_UART_CLEAR_OREFLAG(handle) do { (void)(handle); } while (0)
#define __HAL_UART_CLEAR_IDLEFLAG(handle) do { (void)(handle); } while (0)

HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(
    UART_HandleTypeDef *uart,
    uint8_t *buffer,
    uint16_t length);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(
    UART_HandleTypeDef *uart,
    uint8_t *buffer,
    uint16_t length);
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(
    UART_HandleTypeDef *uart);
uint32_t HAL_GetTick(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_STM32F4XX_HAL_H */
