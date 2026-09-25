/**
 * @file    host_service.c
 * @brief   USART1 主机协议的任务级业务编排。
 */
#include "host_service.h"
#include "host_status_reporter.h"

#include <string.h>

static bool time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void reset_watchdog_stop_results(struct host_service *service)
{
    uint8_t axis;

    if (service == NULL) {
        return;
    }

    service->watchdog_stop_attempted = false;
    for (axis = 0U; axis < HOST_DISPATCH_AXIS_COUNT; ++axis) {
        service->watchdog_stop_results[axis] = MOTOR_ERR_NOT_INITIALIZED;
    }
}

/*
 * 看门狗锁存后的保护动作。
 *
 * 该动作必须在任务上下文执行，并且逐轴独立尝试。不能因为一轴没有
 * 初始化或停止失败而跳过其他轴；也不能用写速度 0 替代公共 motor_stop()。
 * 具体驱动是否支持 STOP 由 motor_base/驱动能力契约决定。
 */
static int perform_watchdog_safety_stop(struct host_service *service)
{
    uint8_t axis;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!host_watchdog_is_latched(&service->watchdog) ||
        service->watchdog_stop_attempted) {
        return HOST_SERVICE_OK;
    }

    /* 先置位，保证同一次任务调度或回调重入时不会重复下发停止。 */
    service->watchdog_stop_attempted = true;
    for (axis = 1U; axis <= HOST_DISPATCH_AXIS_COUNT; ++axis) {
        struct motor_base *motor = service->axes[axis - 1U];
        int ret = motor == NULL
                      ? MOTOR_ERR_NOT_INITIALIZED
                      : motor_stop(motor);

        service->watchdog_stop_results[axis - 1U] = ret;
        if (ret != MOTOR_OK && first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    return first_error;
}

static bool command_is_safety(uint8_t command)
{
    return command == HOST_PROTOCOL_CMD_STOP ||
           command == HOST_PROTOCOL_CMD_STOP_ALL ||
           command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG;
}

static void remember_error(struct host_service *service, int error)
{
    if (service != NULL && error != HOST_SERVICE_OK &&
        error != HOST_SERVICE_STATUS_DROPPED) {
        service->last_error = error;
    }
}

static int enqueue_response(struct host_service *service,
                            const struct host_protocol_frame *response)
{
    enum host_transport_tx_priority priority =
        command_is_safety(response->command)
            ? HOST_TRANSPORT_TX_PRIORITY_SAFETY
            : HOST_TRANSPORT_TX_PRIORITY_RESPONSE;

    return host_transport_enqueue_tx_frame(&service->transport, response,
                                           priority);
}

static int publish_status_frame(struct host_service *service,
                                uint8_t axis,
                                uint32_t now_ms)
{
    struct host_protocol_frame request;
    struct host_protocol_frame response;
    bool has_response = false;
    int ret;

    host_protocol_frame_init(&request, HOST_PROTOCOL_TYPE_REQUEST, 0U,
                             HOST_PROTOCOL_CMD_GET_STATUS, axis);
    ret = host_dispatch_handle(&service->dispatch, &request, now_ms,
                               &response, &has_response);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    if (!has_response) {
        return HOST_PROTOCOL_ERR_CALLBACK;
    }

    /*
     * type=0x82 状态上报必须始终携带固定 40 字节 payload。GET_STATUS
     * 失败时，普通响应只携带 result:u16；这里将该错误结果重新包装为
     * 固定状态块，并清除所有业务有效位，避免上位机把缺失数据的 0 当成
     * 真实测量值。
     */
    if (response.payload_length != HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE) {
        struct host_status_reporter_snapshot snapshot = {0};
        uint16_t result;

        if (response.payload_length != sizeof(result)) {
            return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
        }
        result = (uint16_t)response.payload[0] |
                 (uint16_t)((uint16_t)response.payload[1] << 8U);
        snapshot.result = result;
        snapshot.watchdog_state_valid =
            host_watchdog_is_ready(&service->watchdog) ||
            host_watchdog_is_latched(&service->watchdog);
        snapshot.watchdog_latched = host_watchdog_is_latched(&service->watchdog);
        ret = host_status_reporter_build_payload(
            &snapshot, response.payload, sizeof(response.payload));
        if (ret != HOST_PROTOCOL_OK) {
            return ret;
        }
        response.payload_length = HOST_STATUS_REPORTER_STATUS_PAYLOAD_SIZE;
    }

    response.type = HOST_PROTOCOL_TYPE_STATUS;
    response.sequence = service->next_status_sequence++;
    return host_transport_enqueue_tx_frame(
        &service->transport, &response,
        HOST_TRANSPORT_TX_PRIORITY_STATUS);
}

int host_service_init(
    struct host_service *service,
    struct motor_base *const axes[HOST_DISPATCH_AXIS_COUNT],
    uint32_t now_ms)
{
    int ret;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (service->initialized) {
        return HOST_SERVICE_ERR_ALREADY_INITIALIZED;
    }

    memset(service, 0, sizeof(*service));
    if (axes != NULL) {
        memcpy(service->axes, axes, sizeof(service->axes));
    }

    ret = host_transport_init(&service->transport);
    if (ret != HOST_TRANSPORT_OK) {
        return ret;
    }
    ret = host_watchdog_init(&service->watchdog, now_ms,
                             HOST_SERVICE_WATCHDOG_TIMEOUT_MS);
    if (ret != HOST_WATCHDOG_OK) {
        return ret;
    }

    host_dispatch_init(&service->dispatch, service->axes,
                       &service->watchdog);
    service->status_period_ms = HOST_SERVICE_STATUS_PERIOD_MS;
    service->next_status_ms = now_ms + service->status_period_ms;
    service->next_status_sequence = 0U;
    reset_watchdog_stop_results(service);
    service->last_error = HOST_SERVICE_OK;
    service->initialized = true;
    return HOST_SERVICE_OK;
}

int host_service_feed_rx(
    struct host_service *service,
    const uint8_t *data,
    size_t length)
{
    int ret;

    if (service == NULL || (data == NULL && length != 0U)) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    ret = host_transport_feed_rx(&service->transport, data, length);
    if (ret != HOST_TRANSPORT_OK) {
        remember_error(service, ret);
    }
    return ret;
}

int host_service_publish_status(
    struct host_service *service,
    uint32_t now_ms)
{
    uint8_t axis;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    for (axis = 1U; axis <= HOST_DISPATCH_AXIS_COUNT; ++axis) {
        int ret = publish_status_frame(service, axis, now_ms);
        if (ret != HOST_TRANSPORT_OK &&
            ret != HOST_TRANSPORT_STATUS_DROPPED) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
        } else if (ret == HOST_TRANSPORT_STATUS_DROPPED &&
                   first_error == HOST_SERVICE_OK) {
            first_error = HOST_SERVICE_STATUS_DROPPED;
        }
    }

    service->next_status_ms = now_ms + service->status_period_ms;
    return first_error;
}

int host_service_process(struct host_service *service, uint32_t now_ms)
{
    struct host_protocol_frame request;
    int first_error = HOST_SERVICE_OK;

    if (service == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }

    /* 看门狗状态在任务上下文推进，锁存后立即执行一次逐轴安全停机。 */
    {
        int ret = host_watchdog_poll(&service->watchdog, now_ms);
        if (ret < HOST_WATCHDOG_OK) {
            remember_error(service, ret);
            first_error = ret;
        }
        ret = perform_watchdog_safety_stop(service);
        if (ret != HOST_SERVICE_OK) {
            /* 安全停机是逐轴尽力而为；单轴失败记录诊断，但不能阻断
             * 其余协议请求和其他轴的保护动作。 */
            remember_error(service, ret);
        }
    }

    for (;;) {
        int ret = host_transport_pop_rx_frame(&service->transport, &request);
        if (ret == HOST_TRANSPORT_ERR_RX_EMPTY) {
            break;
        }
        if (ret != HOST_TRANSPORT_OK) {
            remember_error(service, ret);
            if (first_error == HOST_SERVICE_OK) {
                first_error = ret;
            }
            break;
        }

        {
            struct host_protocol_frame response;
            bool has_response = false;

            ret = host_dispatch_handle(&service->dispatch, &request, now_ms,
                                       &response, &has_response);
            if (ret != HOST_PROTOCOL_OK) {
                remember_error(service, ret);
                if (first_error == HOST_SERVICE_OK) {
                    first_error = ret;
                }
                continue;
            }

            /* host_dispatch 也可能在处理请求时发现超时；这里补做一次
             * 锁存保护动作，确保不会依赖下一次 service_process。 */
            ret = perform_watchdog_safety_stop(service);
            if (ret != HOST_SERVICE_OK) {
                /* 安全停机是逐轴尽力而为；单轴失败记录诊断，但不能阻断
                 * 其余协议请求和其他轴的保护动作。 */
                remember_error(service, ret);
            }

            /* CLEAR_WATCHDOG 成功后才允许下一次锁存重新执行保护动作。
             * 仅收到普通 HEARTBEAT 不会清除锁存，也不会重置该记录。 */
            if (request.command == HOST_PROTOCOL_CMD_CLEAR_WATCHDOG &&
                !host_watchdog_is_latched(&service->watchdog)) {
                reset_watchdog_stop_results(service);
            }

            if (has_response) {
                ret = enqueue_response(service, &response);
                if (ret != HOST_TRANSPORT_OK) {
                    remember_error(service, ret);
                    if (first_error == HOST_SERVICE_OK) {
                        first_error = ret;
                    }
                }
            }
        }
    }

    if (time_reached(now_ms, service->next_status_ms)) {
        int ret = host_service_publish_status(service, now_ms);
        if (ret != HOST_SERVICE_OK && first_error == HOST_SERVICE_OK) {
            first_error = ret;
        }
    }

    return first_error;
}

int host_service_pop_tx_bytes(
    struct host_service *service,
    uint8_t *buffer,
    size_t capacity,
    size_t *length)
{
    if (service == NULL || buffer == NULL || length == NULL) {
        return HOST_SERVICE_ERR_INVALID_ARGUMENT;
    }
    if (!service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return host_transport_pop_tx_bytes(&service->transport, buffer, capacity,
                                       length);
}

int host_service_last_error(const struct host_service *service)
{
    if (service == NULL || !service->initialized) {
        return HOST_SERVICE_ERR_NOT_INITIALIZED;
    }
    return service->last_error;
}
