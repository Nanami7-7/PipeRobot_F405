/**
 * @file    host_runtime.c
 * @brief   STM32 主机电机服务运行时胶水层。
 */
#include "host_runtime.h"
#include "task.h"

#include <stdbool.h>
#include <string.h>

/* USART2 句柄由 CubeMX 在 usart.c 定义；这里只做外部声明，避免把
 * host 测试链接到板级 usart.h。 */
extern UART_HandleTypeDef huart2;

static void remember_error(struct host_runtime *runtime, int error)
{
    if (runtime != NULL && error != HOST_RUNTIME_OK &&
        error != HOST_RUNTIME_STATUS_DROPPED &&
        error != HOST_TRANSPORT_STM32_ERR_TX_BUSY) {
        runtime->last_error = error;
    }
}

static void note_health_progress(struct host_runtime *runtime,
                                 uint32_t component,
                                 uint32_t now_ms)
{
    uint32_t bit;

    taskENTER_CRITICAL();
    runtime->health_progress_seen_mask |= component;
    for (bit = 1U; bit != 0U; bit <<= 1U) {
        if ((component & bit) == 0U) {
            continue;
        }
        if (bit == HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE) {
            runtime->health_last_progress_ms[0] = now_ms;
        } else if (bit == HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK) {
            runtime->health_last_progress_ms[1] = now_ms;
        } else if (bit == HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE) {
            runtime->health_last_progress_ms[2] = now_ms;
        }
    }
    taskEXIT_CRITICAL();
}

static uint32_t read_health_progress_mask(
    const struct host_runtime *runtime,
    uint32_t now_ms)
{
    uint32_t mask;
    uint32_t bit;

    taskENTER_CRITICAL();
    mask = 0U;
    for (bit = 1U; bit != 0U; bit <<= 1U) {
        uint32_t last_progress_ms;
        uint32_t index;

        if ((runtime->health_progress_seen_mask & bit) == 0U) {
            continue;
        }
        if (bit == HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE) {
            index = 0U;
        } else if (bit == HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK) {
            index = 1U;
        } else if (bit == HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE) {
            index = 2U;
        } else {
            continue;
        }
        last_progress_ms = runtime->health_last_progress_ms[index];
        if ((uint32_t)(now_ms - last_progress_ms) <
            HOST_RUNTIME_HEALTH_PROGRESS_WINDOW_MS) {
            mask |= bit;
        }
    }
    taskEXIT_CRITICAL();
    return mask;
}

static bool dependency_present(
    const struct host_runtime_dependency *dependency)
{
    return dependency != NULL &&
           (dependency->context != NULL || dependency->init != NULL ||
            dependency->deinit != NULL || dependency->poll != NULL ||
            dependency->mark_progress != NULL);
}

static bool runtime_has_components(const struct host_runtime *runtime)
{
    return runtime != NULL &&
           (runtime->dc_mutex != NULL || runtime->worker_ready != 0U || runtime->executor_ready != 0U ||
            runtime->executor_bound != 0U || runtime->sync_port_ready != 0U ||
            runtime->async_port_ready != 0U || runtime->service_ready != 0U ||
            runtime->transport_ready != 0U ||
            runtime->aux_io_attached != 0U ||
            runtime->diagnostics_attached != 0U ||
            runtime->aux_dependency_ready != 0U ||
            runtime->diagnostics_dependency_ready != 0U ||
            runtime->health_dependency_ready != 0U ||
            runtime->initialized != 0U);
}

static int initialize_dependency(struct host_runtime_dependency *dependency,
                                 uint32_t now_ms)
{
    if (!dependency_present(dependency) || dependency->init == NULL) {
        return HOST_RUNTIME_OK;
    }
    return dependency->init(dependency->context, now_ms);
}

static int poll_dependency(const struct host_runtime_dependency *dependency,
                           uint8_t ready,
                           uint32_t now_ms)
{
    if (ready == 0U || dependency == NULL || dependency->poll == NULL) {
        return HOST_RUNTIME_OK;
    }
    return dependency->poll(dependency->context, now_ms);
}

static int mark_health_progress_internal(struct host_runtime *runtime,
                                         uint32_t component,
                                         uint32_t now_ms,
                                         bool require_dependency)
{
    int ret;

    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->health_dependency_ready == 0U ||
        runtime->health_dependency.mark_progress == NULL) {
        if (require_dependency) {
            return HOST_RUNTIME_ERR_NOT_SUPPORTED;
        }
        note_health_progress(runtime, component, now_ms);
        return HOST_RUNTIME_OK;
    }

    ret = runtime->health_dependency.mark_progress(
        runtime->health_dependency.context, component, now_ms);
    if (ret != HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
    } else {
        note_health_progress(runtime, component, now_ms);
    }
    return ret;
}

static int stop_attached_aux_io(struct host_runtime *runtime)
{
    int ret;

    if (runtime == NULL || runtime->aux_io == NULL) {
        return HOST_RUNTIME_OK;
    }

    /* 只要对象是预初始化的，或 dependency init 已成功，就可以安全停车。 */
    if (runtime->aux_dependency_ready == 0U &&
        runtime->aux_io_dependency.init != NULL) {
        return HOST_RUNTIME_OK;
    }

    ret = aux_io_set_motion_request(runtime->aux_io, false, false,
                                    runtime->last_now_ms);
    if (ret != AUX_IO_OK) {
        return ret;
    }
    ret = aux_io_update(runtime->aux_io, runtime->last_now_ms);
    return ret;
}

/* 先清理可选依赖；失败时保留状态，让调用方可重试 deinit。 */
static int release_optional_components(struct host_runtime *runtime)
{
    int first_error = HOST_RUNTIME_OK;
    int ret;

    ret = stop_attached_aux_io(runtime);
    if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
        first_error = ret;
    }

    if (runtime->aux_dependency_ready != 0U &&
        runtime->aux_io_dependency.deinit != NULL) {
        ret = runtime->aux_io_dependency.deinit(
            runtime->aux_io_dependency.context);
        if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
            first_error = ret;
        }
    }

    if (runtime->diagnostics_dependency_ready != 0U &&
        runtime->diagnostics_storage_dependency.deinit != NULL) {
        ret = runtime->diagnostics_storage_dependency.deinit(
            runtime->diagnostics_storage_dependency.context);
        if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
            first_error = ret;
        }
    }

    if (runtime->health_dependency_ready != 0U &&
        runtime->health_dependency.deinit != NULL) {
        ret = runtime->health_dependency.deinit(
            runtime->health_dependency.context);
        if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
            first_error = ret;
        }
    }

    if (first_error != HOST_RUNTIME_OK) {
        remember_error(runtime, first_error);
        return first_error;
    }

    runtime->aux_io = NULL;
    runtime->diagnostics = NULL;
    memset(&runtime->aux_io_dependency, 0,
           sizeof(runtime->aux_io_dependency));
    memset(&runtime->diagnostics_storage_dependency, 0,
           sizeof(runtime->diagnostics_storage_dependency));
    memset(&runtime->health_dependency, 0,
           sizeof(runtime->health_dependency));
    runtime->aux_io_attached = 0U;
    runtime->diagnostics_attached = 0U;
    runtime->aux_dependency_ready = 0U;
    runtime->diagnostics_dependency_ready = 0U;
    runtime->health_dependency_ready = 0U;
    return HOST_RUNTIME_OK;
}

/* 依赖逆序清理；失败时保留状态，让调用方停止任务后可重试 deinit。 */
static int release_components(struct host_runtime *runtime)
{
    int ret;

    ret = release_optional_components(runtime);
    if (ret != HOST_RUNTIME_OK) {
        return ret;
    }

    if (runtime->transport2_ready != 0U) {
        ret = host_transport_stm32_deinit(&runtime->transport_stm32_2);
        if (ret != HOST_TRANSPORT_STM32_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->transport2_ready = 0U;
    }

    if (runtime->transport_ready != 0U) {
        ret = host_transport_stm32_deinit(&runtime->transport_stm32);
        if (ret != HOST_TRANSPORT_STM32_OK) {
            remember_error(runtime, ret);
            return ret;
        }
        runtime->transport_ready = 0U;
    }

    /* transport 已停止后，service 的内嵌队列和 attachment 才可清零。 */
    if (runtime->service_ready != 0U) {
        memset(&runtime->service, 0, sizeof(runtime->service));
        runtime->service_ready = 0U;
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

    if (runtime->dc_mutex != NULL) {
        vSemaphoreDelete(runtime->dc_mutex);
        runtime->dc_mutex = NULL;
    }
    runtime->dc_motor = NULL;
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

static void runtime_dc_lock(void *context)
{
    struct host_runtime *runtime = context;
    (void)xSemaphoreTake(runtime->dc_mutex, portMAX_DELAY);
}
static void runtime_dc_unlock(void *context)
{
    struct host_runtime *runtime = context;
    (void)xSemaphoreGive(runtime->dc_mutex);
}

static int initialize_optional_components(
    struct host_runtime *runtime,
    const struct host_runtime_config *config,
    uint32_t now_ms)
{
    int ret;

    if (config == NULL) {
        return HOST_RUNTIME_OK;
    }

    runtime->aux_io = config->aux_io;
    runtime->diagnostics = config->diagnostics;
    runtime->aux_io_dependency = config->aux_io_dependency;
    runtime->diagnostics_storage_dependency =
        config->diagnostics_storage_dependency;
    runtime->health_dependency = config->health_dependency;
    runtime->aux_io_attached = runtime->aux_io != NULL ? 1U : 0U;
    runtime->diagnostics_attached = runtime->diagnostics != NULL ? 1U : 0U;

    if (dependency_present(&runtime->aux_io_dependency)) {
        ret = initialize_dependency(&runtime->aux_io_dependency, now_ms);
        if (ret != HOST_RUNTIME_OK) {
            return ret;
        }
        runtime->aux_dependency_ready = 1U;
    }

    if (dependency_present(&runtime->diagnostics_storage_dependency)) {
        ret = initialize_dependency(&runtime->diagnostics_storage_dependency,
                                    now_ms);
        if (ret != HOST_RUNTIME_OK) {
            return ret;
        }
        runtime->diagnostics_dependency_ready = 1U;
    }

    if (dependency_present(&runtime->health_dependency)) {
        ret = initialize_dependency(&runtime->health_dependency, now_ms);
        if (ret != HOST_RUNTIME_OK) {
            return ret;
        }
        runtime->health_dependency_ready = 1U;
    }

    return HOST_RUNTIME_OK;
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
    runtime->service_ready = 1U;
    runtime->service.dispatch.vehicle = runtime->vehicle;
    ret = host_service_attach_dc_motor(&runtime->service, runtime->dc_motor);
    if (ret != HOST_SERVICE_OK) return ret;

    if (runtime->aux_io != NULL) {
        ret = host_service_attach_aux_io(&runtime->service, runtime->aux_io);
        if (ret != HOST_SERVICE_OK) {
            return ret;
        }
    }
    runtime->service.aux_service.vehicle_control_attached = true;
    if (runtime->diagnostics != NULL) {
        ret = host_service_attach_diagnostics(&runtime->service,
                                              runtime->diagnostics);
        if (ret != HOST_SERVICE_OK) {
            return ret;
        }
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

    /* 第二条主机链路（USART2）绑定到 service->transport2。绑定失败时
     * 降级为单链路（例如 host 测试环境没有 USART2 的 DMA），不阻断 USART1。 */
    runtime->transport2_ready = 0U;
    ret = host_transport_stm32_init(
        &runtime->transport_stm32_2, &huart2, &runtime->service.transport2);
    if (ret == HOST_TRANSPORT_STM32_OK) {
        ret = host_transport_stm32_start_rx(&runtime->transport_stm32_2);
        if (ret == HOST_TRANSPORT_STM32_OK) {
            runtime->transport2_ready = 1U;
        } else {
            (void)host_transport_stm32_deinit(&runtime->transport_stm32_2);
        }
    }

    return HOST_RUNTIME_OK;
}

static int init_common(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms,
    const struct host_runtime_config *config,
    bool asynchronous)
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
    runtime->last_now_ms = now_ms;

    if (config != NULL && config->dc_motor != NULL) {
        runtime->dc_motor = config->dc_motor;
    } else {
        struct dc_motor_config dc_config = {0};
        runtime->dc_mutex = xSemaphoreCreateMutex();
        if (runtime->dc_mutex == NULL) return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
        dc_config.context = runtime;
        dc_config.lock = runtime_dc_lock;
        dc_config.unlock = runtime_dc_unlock;
        (void)dc_motor_init(&runtime->default_dc_motor, &dc_config);
        runtime->dc_motor = &runtime->default_dc_motor;
    }

    if (config != NULL && config->vehicle != NULL) {
        runtime->vehicle = config->vehicle;
    } else {
        struct vehicle_drive_config vehicle_config = {0};
        (void)vehicle_drive_init(&runtime->default_vehicle, &vehicle_config, now_ms);
        runtime->vehicle = &runtime->default_vehicle;
    }

    /* 可选扩展先初始化：尤其是 aux IO，必须在启动 UART 接收前进入安全态。 */
    ret = initialize_optional_components(runtime, config, now_ms);
    if (ret != HOST_RUNTIME_OK) {
        return rollback_init(runtime, ret);
    }

    if (asynchronous) {
        ret = host_motor_async_port_init(&runtime->motor_async_port, axes);
        if (ret != HOST_MOTOR_PORT_OK) {
            return rollback_init(runtime, ret);
        }
        runtime->async_port_ready = 1U;
        runtime->motor_async_port.worker.dc = runtime->dc_motor;
        runtime->motor_async_port.worker.vehicle = runtime->vehicle;

        ret = init_service_and_transport(runtime, uart, axes,
                                          &runtime->motor_async_port.port,
                                          now_ms);
    } else {
        ret = host_motor_worker_init(&runtime->motor_worker, axes);
        if (ret != HOST_MOTOR_WORKER_OK) {
            return rollback_init(runtime, ret);
        }
        runtime->worker_ready = 1U;
        runtime->motor_worker.dc = runtime->dc_motor;
        runtime->motor_worker.vehicle = runtime->vehicle;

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
    }
    if (ret != HOST_RUNTIME_OK) {
        return rollback_init(runtime, ret);
    }

    runtime->last_error = HOST_RUNTIME_OK;
    runtime->initialized = 1U;
    return HOST_RUNTIME_OK;
}

int host_runtime_init(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    return host_runtime_init_with_config(runtime, uart, axes, now_ms, NULL);
}

int host_runtime_init_with_config(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms,
    const struct host_runtime_config *config)
{
    return init_common(runtime, uart, axes, now_ms, config, false);
}

int host_runtime_init_async(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    return host_runtime_init_async_with_config(runtime, uart, axes, now_ms,
                                               NULL);
}

int host_runtime_init_async_with_config(
    struct host_runtime *runtime,
    UART_HandleTypeDef *uart,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms,
    const struct host_runtime_config *config)
{
    return init_common(runtime, uart, axes, now_ms, config, true);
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

    /* 从释放第一个组件前起，运行时就不再接受 poll。 */
    runtime->initialized = 0U;
    ret = release_components(runtime);
    if (ret != HOST_RUNTIME_OK) {
        return ret;
    }

    memset(runtime, 0, sizeof(*runtime));
    return HOST_RUNTIME_OK;
}

int host_runtime_attach_motor_axis(struct host_runtime *runtime,
                                   uint8_t logical_axis,
                                   struct motor_base *motor)
{
    uint8_t index;

    if (runtime == NULL || motor == NULL || logical_axis < 1U ||
        logical_axis > 3U) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U || runtime->async_port_ready == 0U ||
        runtime->service_ready == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }

    index = (uint8_t)(logical_axis - 1U);
    if (runtime->motor_async_port.axes[index] != NULL &&
        runtime->motor_async_port.axes[index] != motor) {
        return HOST_RUNTIME_ERR_ALREADY_INITIALIZED;
    }
    if (runtime->motor_async_port.axes[index] == motor) {
        return HOST_RUNTIME_OK;
    }
    if (!host_motor_worker_is_idle(&runtime->motor_async_port.worker)) {
        return HOST_RUNTIME_MOTOR_BUSY;
    }
    taskENTER_CRITICAL();
    runtime->service.dispatch.axes[index] = motor;
    runtime->motor_async_port.axes[index] = motor;
    runtime->motor_async_port.worker.axes[index] = motor;
    taskEXIT_CRITICAL();
    return HOST_RUNTIME_OK;
}

int host_runtime_attach_diagnostics_worker(
    struct host_runtime *runtime,
    struct diagnostics *diagnostics,
    struct diagnostics_worker *worker)
{
    int ret;

    if (runtime == NULL || diagnostics == NULL || worker == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U || runtime->service_ready == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    if (runtime->diagnostics != NULL && runtime->diagnostics != diagnostics) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->diagnostics != NULL && runtime->diagnostics == diagnostics &&
        runtime->service.storage_worker == worker) {
        return HOST_RUNTIME_OK;
    }

    ret = host_service_attach_diagnostics(&runtime->service, diagnostics);
    if (ret != HOST_SERVICE_OK) {
        return ret;
    }
    /* attach_diagnostics reinitializes the diagnostic service and clears its
     * worker binding, so the worker must be rebound afterwards. */
    ret = host_service_attach_storage_worker(&runtime->service, worker, false);
    if (ret != HOST_SERVICE_OK) {
        return ret;
    }
    runtime->diagnostics = diagnostics;
    runtime->diagnostics_attached = 1U;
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
    runtime->last_now_ms = now_ms;

    /* 外部 aux adapter 可先推进底层 IO；状态机本身仍由 host_service 驱动。 */
    ret = poll_dependency(&runtime->aux_io_dependency,
                          runtime->aux_dependency_ready, now_ms);
    if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }

    ret = host_transport_stm32_process_rx(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }
    if (runtime->transport2_ready != 0U) {
        ret = host_transport_stm32_process_rx(&runtime->transport_stm32_2);
        if (ret != HOST_TRANSPORT_STM32_OK) {
            remember_error(runtime, ret);
            first_error = ret;
        }
    }

    /* 即使 RX 交接报告了队列溢出，也继续处理已经成功入队的完整帧。 */
    ret = host_service_set_task_health(&runtime->service,
                                       read_health_progress_mask(runtime, now_ms));
    if (ret != HOST_SERVICE_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }
    ret = host_service_process(&runtime->service, now_ms);
    if (ret != HOST_SERVICE_OK &&
        ret != HOST_SERVICE_STATUS_DROPPED &&
        first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }

    if (ret == HOST_SERVICE_OK || ret == HOST_SERVICE_STATUS_DROPPED) {
        int health_ret = mark_health_progress_internal(
            runtime, HOST_RUNTIME_HEALTH_COMPONENT_HOST_SERVICE, now_ms,
            false);
        if (health_ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
            first_error = health_ret;
        }
    }

    ret = poll_dependency(&runtime->diagnostics_storage_dependency,
                          runtime->diagnostics_dependency_ready, now_ms);
    if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }
    if (ret == HOST_RUNTIME_OK &&
        (runtime->diagnostics_attached != 0U ||
         runtime->diagnostics_dependency_ready != 0U)) {
        int health_ret = mark_health_progress_internal(
            runtime, HOST_RUNTIME_HEALTH_COMPONENT_DIAGNOSTIC_STORAGE,
            now_ms, false);
        if (health_ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
            first_error = health_ret;
        }
    }

    ret = host_transport_stm32_pump_tx(&runtime->transport_stm32);
    if (ret != HOST_TRANSPORT_STM32_OK &&
        ret != HOST_TRANSPORT_STM32_ERR_TX_BUSY &&
        first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }
    if (runtime->transport2_ready != 0U) {
        ret = host_transport_stm32_pump_tx(&runtime->transport_stm32_2);
        if (ret != HOST_TRANSPORT_STM32_OK &&
            ret != HOST_TRANSPORT_STM32_ERR_TX_BUSY &&
            first_error == HOST_RUNTIME_OK) {
            remember_error(runtime, ret);
            first_error = ret;
        }
    }

    ret = poll_dependency(&runtime->health_dependency,
                          runtime->health_dependency_ready, now_ms);
    if (ret != HOST_RUNTIME_OK && first_error == HOST_RUNTIME_OK) {
        remember_error(runtime, ret);
        first_error = ret;
    }

    return first_error;
}

int host_runtime_mark_health_progress(struct host_runtime *runtime,
                                      uint32_t component,
                                      uint32_t now_ms)
{
    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    return mark_health_progress_internal(runtime, component, now_ms, true);
}

int host_runtime_freeze_prefault(struct host_runtime *runtime)
{
    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U || runtime->service_ready == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    return host_service_freeze_prefault(&runtime->service);
}

int host_runtime_read_prefault_snapshot(
    const struct host_runtime *runtime,
    struct diagnostics_prefault_sample *out,
    size_t capacity,
    size_t *out_count)
{
    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->service_ready == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    return host_service_read_prefault_snapshot(&runtime->service, out,
                                               capacity, out_count);
}

int host_runtime_motor_control_step(struct host_runtime *runtime,
                                    uint32_t now_ms)
{
    int ret;
    int health_ret;

    if (runtime == NULL) {
        return HOST_RUNTIME_ERR_INVALID_ARGUMENT;
    }
    if (runtime->initialized == 0U) {
        return HOST_RUNTIME_ERR_NOT_INITIALIZED;
    }
    if (runtime->async_port_ready == 0U) {
        return HOST_RUNTIME_ERR_NOT_SUPPORTED;
    }

    runtime->motor_async_port.worker.now_ms = now_ms;
    /* The motor task owns local GPIO/PWM updates and latches global safety
     * incidents before accepting further queued targets. */
    runtime->vehicle->safety_inhibited =
        host_watchdog_is_latched(&runtime->service.watchdog) ||
        runtime->service.fault_incident_active;
    if (runtime->vehicle->safety_inhibited) {
        if (!runtime->vehicle->watchdog_latched)
            (void)vehicle_drive_latch_watchdog(runtime->vehicle, now_ms);
    } else if (runtime->vehicle->watchdog_latched && !runtime->vehicle->fault) {
        /* 主机看门狗已被上位机显式解锁：自动跟进清掉车辆侧的锁存，
         * 与 dc_motor 在 CLEAR_WATCHDOG 里的处理保持一致，免得调用方
         * 还要额外记一条 CLEAR_VEHICLE_FAULT 才能动车。 */
        (void)vehicle_drive_clear_fault(runtime->vehicle);
    }
    ret = host_motor_async_port_process_one(&runtime->motor_async_port);
    if (runtime->vehicle->config.configured &&
        !runtime->vehicle->fault && !runtime->vehicle->watchdog_latched)
        (void)vehicle_drive_update(runtime->vehicle, now_ms);
    /* 推进直流电机挂起的反向请求（收到反向命令时先刹车，guard 后执行）。 */
    if (runtime->dc_motor != NULL) {
        (void)dc_motor_update(runtime->dc_motor, now_ms);
    }
    health_ret = mark_health_progress_internal(
        runtime, HOST_RUNTIME_HEALTH_COMPONENT_MOTOR_TASK,
        now_ms, false);
    if (health_ret != HOST_RUNTIME_OK &&
        (ret == HOST_MOTOR_PORT_OK || ret == HOST_MOTOR_PORT_ERR_EMPTY ||
         ret == HOST_MOTOR_PORT_ERR_BUSY)) {
        return health_ret;
    }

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
