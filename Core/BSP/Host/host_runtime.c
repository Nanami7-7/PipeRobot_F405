/**
 * @file    host_runtime.c
 * @brief   STM32 主机电机服务运行时胶水层。
 */
#include "host_runtime.h"

#include <stdbool.h>
#include <string.h>

static void remember_error(struct host_runtime *runtime, int error)
{
    if (runtime != NULL && error != HOST_RUNTIME_OK &&
        error != HOST_RUNTIME_STATUS_DROPPED &&
        error != HOST_TRANSPORT_STM32_ERR_TX_BUSY) {
        runtime->last_error = error;
    }
}

static bool runtime_has_components(const struct host_runtime *runtime)
{
    return runtime != NULL &&
           (runtime->worker_ready != 0U || runtime->executor_ready != 0U ||
            runtime->executor_bound != 0U || runtime->sync_port_ready != 0U ||
            runtime->async_port_ready != 0U || runtime->transport_ready != 0U ||
            runtime->initialized != 0U);
}

/* 依赖逆序清理；失败时保留状态，让调用方停止任务后可重试 deinit。 */
static int release_components(struct host_runtime *runtime)
{
    int ret;

    if (runtime->transport_ready != 0U) {
        ret = host_transport_stm32_deinit(&runtime->transport_stm32);
        if (ret != HOST_TRANSPORT_STM32_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->transport_ready = 0U;
    }

    if (runtime->sync_port_ready != 0U) {
        ret = host_motor_sync_port_deinit(&runtime->motor_sync_port,
                                            &runtime->motor_job_port);
        if (ret != HOST_MOTOR_PORT_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->sync_port_ready = 0U;
    }

    if (runtime->async_port_ready != 0U) {
        ret = host_motor_async_port_deinit(&runtime->motor_async_port);
        if (ret != HOST_MOTOR_PORT_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->async_port_ready = 0U;
    }

    if (runtime->executor_bound != 0U) {
        ret = host_motor_executor_unbind(&runtime->motor_executor);
        if (ret != HOST_MOTOR_EXECUTOR_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->executor_bound = 0U;
    }

    if (runtime->executor_ready != 0U) {
        ret = host_motor_executor_deinit(&runtime->motor_executor);
        if (ret != HOST_MOTOR_EXECUTOR_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->executor_ready = 0U;
    }

    if (runtime->worker_ready != 0U) {
        ret = host_motor_worker_deinit(&runtime->motor_worker);
        if (ret != HOST_MOTOR_WORKER_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->worker_ready = 0U;
    }

    return HOST_RUNTIME_OK;
}

static int rollback_init(struct host_runtime *runtime, int init_error)
{
    int cleanup_error = release_components(runtime);

    if (cleanup_error == HOST_RUNTIME_OK) {
        memset(runtime, 0, sizeof(*runtime));
        return init_error;
    }

    /* 保存首个初始化失败原因；组件状态仍保留，允许显式 deinit 重试。 */
    runtime->initialized = 0U;
    runtime->last_error = init_error;
    return init_error;
}

static int init_service_and_transport(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    struct host_motor_job_port *job_port,
    uint32_t now_ms)
{
    int ret;

    ret = host_service_init(&runtime->service, axes, job_port, now_ms);
    if (ret != HOST_SERVICE_OK) {
        return ret;
    }

    ret = host_transport_stm32_init(
        &runtime->transport_stm32, uart, &runtime->service.transport);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        return ret;
    }
    runtime->transport_ready = 1U;

    ret = host_transport_stm32_start_rx(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        return ret;
    }

    return HOST_RUNTIME_OK;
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
    if (runtime_has_components(runtime)) {
        return HOST_RUNTIME_ERR_ALREADY_INITIALIZED;
    }

    /* 运行时对象必须由静态存储或调用者先以 {0} 初始化。 */
    memset(runtime, 0, sizeof(*runtime));

    ret = host_motor_worker_init(&runtime->motor_worker, axes);
    if (ret != HOST_MOTOR_WORKER_OK) {
        return rollback_init(runtime, ret);
    }
    runtime->worker_ready = 1U;

    ret = host_motor_executor_init(&runtime->motor_executor);
    if (ret != HOST_MOTOR_EXECUTOR_OK) {
        return rollback_init(runtime, ret);
    }
    runtime->executor_ready = 1U;

    ret = host_motor_executor_bind(&runtime->motor_executor,
                                   &runtime->motor_worker);
    if (ret != HOST_MOTOR_EXECUTOR_OK) {
        return rollback_init(runtime, ret);
    }
    runtime->executor_bound = 1U;

    ret = host_motor_sync_port_init(&runtime->motor_sync_port,
                                    &runtime->motor_job_port,
                                    &runtime->motor_executor);
    if (ret != HOST_MOTOR_PORT_OK) {
        return rollback_init(runtime, ret);
    }
    runtime->sync_port_ready = 1U;

    ret = init_service_and_transport(runtime, uart, axes,
                                     &runtime->motor_job_port, now_ms);
    if (ret != HOST_RUNTIME_OK) {
        return rollback_init(runtime, ret);
    }

    runtime->last_error = HOST_RUNTIME_OK;
    runtime->initialized = 1U;
    return HOST_RUNTIME_OK;
}

int host_runtime_init_async(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    int ret;

    if (runtime == NULL || uart == NULL || axes == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime_has_components(runtime)) {
        return HOST_RUNTIME_ERR_ALREADY_INITIALIZED;
    }

    /* 运行时对象必须由静态存储或调用者先以 {0} 初始化。 */
    memset(runtime, 0, sizeof(*runtime));

    ret = host_motor_async_port_init(&runtime->motor_async_port, axes);
    if (ret != HOST_MOTOR_PORT_OK) {
        return rollback_init(runtime, ret);
    }
    runtime->async_port_ready = 1U;

    ret = init_service_and_transport(runtime, uart, axes,
                                     &runtime->motor_async_port.port, now_ms);
    if (ret != HOST_RUNTIME_OK) {
        return rollback_init(runtime, ret);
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
    if (!runtime_has_components(runtime)) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }

    /* 从释放第一个组件前起，运行时就不再接受 poll；若清理失败，调用方仍可重试 deinit。 */
    runtime->initialized = 0U;
    ret = release_components(runtime);
    if (ret != HOST_RUNTIME_OK) {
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

int host_runtime_motor_control_step(struct host_runtime *runtime)
{
    int ret;

    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    if (runtime->async_port_ready == 0U) {
        return HOST_RUNTIME_ERR_NOT_SUPPORTED;
    }

    ret = host_motor_async_port_process_one(&runtime->motor_async_port);
    if (ret == HOST_MOTOR_PORT_OK) {
        return HOST_RUNTIME_OK;
    }
    if (ret == HOST_MOTOR_PORT_ERR_EMPTY) {
        return HOST_RUNTIME_MOTOR_IDLE;
    }
    if (ret == HOST_MOTOR_PORT_ERR_BUSY) {
        return HOST_RUNTIME_MOTOR_BUSY;
    }

    remember_error(runtime, ret);
    return ret;
}

int host_runtime_last_error(const struct host_runtime *runtime)
{
    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (!runtime_has_components(runtime)) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    return runtime->last_error;
}
