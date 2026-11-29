#include "stm32_iwdg_adapter.h"

int stm32_iwdg_adapter_init(
    struct stm32_iwdg_adapter *adapter,
    IWDG_HandleTypeDef *handle)
{
    if (adapter == NULL) {
        return STM32_IWDG_ADAPTER_ERR_INVALID_ARGUMENT;
    }

    /* Do not leave a previously usable adapter armed after a bad re-init. */
    adapter->handle = NULL;
    adapter->last_error = STM32_IWDG_ADAPTER_ERR_INVALID_ARGUMENT;
    adapter->last_hal_status = (int)HAL_ERROR;
    adapter->refresh_count = 0U;
    adapter->initialized = false;

    if (handle == NULL || handle->Instance == NULL) {
        return STM32_IWDG_ADAPTER_ERR_INVALID_ARGUMENT;
    }

    adapter->handle = handle;
    adapter->last_error = 0;
    adapter->last_hal_status = (int)HAL_OK;
    adapter->refresh_count = 0U;
    adapter->initialized = true;
    return STM32_IWDG_ADAPTER_OK;
}

int stm32_iwdg_adapter_refresh(void *context)
{
    struct stm32_iwdg_adapter *adapter = context;
    HAL_StatusTypeDef status;

    if (adapter == NULL || !adapter->initialized ||
        adapter->handle == NULL || adapter->handle->Instance == NULL) {
        if (adapter != NULL) {
            adapter->last_error = STM32_IWDG_ADAPTER_ERR_INVALID_ARGUMENT;
            adapter->last_hal_status = (int)HAL_ERROR;
        }
        return STM32_IWDG_ADAPTER_ERR_INVALID_ARGUMENT;
    }

    /* This is the only HAL IWDG operation in the adapter. */
    status = HAL_IWDG_Refresh(adapter->handle);
    adapter->last_hal_status = (int)status;
    if (status != HAL_OK) {
        adapter->last_error = STM32_IWDG_ADAPTER_ERR_REFRESH;
        return STM32_IWDG_ADAPTER_ERR_REFRESH;
    }

    adapter->last_error = 0;
    adapter->refresh_count++;
    return STM32_IWDG_ADAPTER_OK;
}
