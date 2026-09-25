/**
 * @file    host_service.c
 * @brief   USART1 主机协议的任务级业务编排。
 */
#include "host_service.h"

#include <string.h>

static bool time_reached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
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

    /* 状态上报沿用 GET_STATUS 的 40 字节 payload，只改变帧类型。 */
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

    /* 看门狗状态在任务上下文周期性推进；安全停机由后续安全服务阶段接管。 */
    {
        int ret = host_watchdog_poll(&service->watchdog, now_ms);
        if (ret < HOST_WATCHDOG_OK) {
            remember_error(service, ret);
            first_error = ret;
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
