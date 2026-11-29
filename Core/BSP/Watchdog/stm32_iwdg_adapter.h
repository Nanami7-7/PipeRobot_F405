#ifndef STM32_IWDG_ADAPTER_H
#define STM32_IWDG_ADAPTER_H

#include <stdbool.h>
#include <stdint.h>

#include "host_iwdg_runtime.h"
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

enum stm32_iwdg_adapter_result {
    STM32_IWDG_ADAPTER_OK = 0,
    STM32_IWDG_ADAPTER_ERR_INVALID_ARGUMENT = -1,
    STM32_IWDG_ADAPTER_ERR_REFRESH = -2
};

struct stm32_iwdg_adapter {
    IWDG_HandleTypeDef *handle;
    int last_error;
    int last_hal_status;
    uint32_t refresh_count;
    bool initialized;
};

/* Stores the caller-owned HAL handle; does not initialize or start IWDG. */
int stm32_iwdg_adapter_init(
    struct stm32_iwdg_adapter *adapter,
    IWDG_HandleTypeDef *handle);

/* host_iwdg_refresh_callback-compatible function. */
int stm32_iwdg_adapter_refresh(void *context);

#ifdef __cplusplus
}
#endif

#endif /* STM32_IWDG_ADAPTER_H */
