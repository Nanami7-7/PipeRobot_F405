/**
 * @file    host_runtime.c
 * @brief   STM32 主机电机服务运行时胶水层。
 */
#include "host_runtime.h"

#include <string.h>

static void remember_error(struct host_runtime *runtime, int error)
{
    if (runtime != NULL && error != HOST_RUNTIME_OK &&
        error != HOST_RUNTIME_STATUS_DROPPED &&
        error != HOST_TRANSPORT_STM32_ERR_TX_BUSY) {
        runtime->last_error = error;
    }
}

int host_runtime_init(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    int ret;

    if (runtime == NULL || uart == NULL || axes == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized != 0U) {
        return HOST_RUNTIME_ERR_ALREADY_INITIALIZED;
    }

    /* 运行时对象必须由静态存储或调用者先以 {0} 初始化。 */
    memset(runtime, 0, sizeof(*runtime));

    ret = host_service_init(&runtime->service, axes, now_ms);
    if (ret != HOST_SERVICE_OK) {
        return ret;
    }

    ret = host_transport_stm32_init(
        &runtime->transport_stm32, uart, &runtime->service.transport);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        memset(runtime, 0, sizeof(*runtime));
        return ret;
    }

    ret = host_transport_stm32_start_rx(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        (void)host_transport_stm32_deinit(&runtime->transport_stm32);
        memset(runtime, 0, sizeof(*runtime));
        return ret;
    }

    runtime->last_error = HOST_RUNTIME_OK;
    runtime->initialized = 1U;
    return HOST_RUNTIME_OK;
}

int host_runtime_deinit(struct host_runtime *runtime)
{
    int ret;

    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }

    ret = host_transport_stm32_deinit(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        remember_error(runtime, ret);
        return ret;
    }

    memset(runtime, 0, sizeof(*runtime));
    return HOST_RUNTIME_OK;
}

int host_runtime_poll(struct host_runtime *runtime, uint32_t now_ms)
{
    int first_error = HOST_RUNTIME_OK;
    int ret;

    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }

    ret = host_transport_stm32_process_rx(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }

    /* 即使 RX 交接报告了队列溢出，也继续处理已经成功入队的完整帧。 */
    ret = host_service_process(&runtime->service, now_ms);
    if (ret != HOST_SERVICE_OK &&
        ret != HOST_SERVICE_STATUS_DROPPED &&
        first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }

    ret = host_transport_stm32_pump_tx(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK &&
        ret != HOST_TRANSPORT_STM32_ERR_TX_BUSY &&
        first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }

    return first_error;
}

int host_runtime_last_error(const struct host_runtime *runtime)
{
    if (runtime == NULL || runtime->initialized == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    return runtime->last_error;
}