#include "host_aux_service.h"

#include <string.h>

static uint16_t map_aux_result(int result)
{
    switch (result) {
    case AUX_IO_OK:
        return HOST_PROTOCOL_RESULT_OK;
    case AUX_IO_ERR_GPIO_UNCONFIGURED:
        return HOST_PROTOCOL_RESULT_NOT_CONFIGURED;
    case AUX_IO_ERR_NOT_INITIALIZED:
        return HOST_PROTOCOL_RESULT_NOT_INITIALIZED;
    case AUX_IO_ERR_GPIO_WRITE:
        return HOST_PROTOCOL_RESULT_FAULT;
    case AUX_IO_ERR_INVALID_ARGUMENT:
    default:
        return HOST_PROTOCOL_RESULT_INVALID_PARAMETER;
    }
}

static int set_result(struct host_protocol_frame *response, uint16_t result)
{
    response->payload_length = HOST_PROTOCOL_RESULT_PAYLOAD_LENGTH;
    return host_protocol_payload_write_u16(response->payload,
                                           response->payload_length,
                                           0U, result);
}

static int set_status_response(struct host_protocol_frame *response,
                               const struct aux_io_status *status)
{
    uint16_t length = HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH;
    uint32_t flags = 0U;
    int ret;

    response->payload_length = length;
    ret = host_protocol_payload_write_u16(response->payload, length, 0U,
                                          HOST_PROTOCOL_RESULT_OK);
    if (ret != HOST_PROTOCOL_OK) {
        return ret;
    }
    ret = host_protocol_payload_write_u8(response->payload, length, 2U,
                                         (uint8_t)status->state);
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 3U,
                                             (uint8_t)status->requested_motion);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 4U,
                                             status->q0_0_level ? 1U : 0U);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 5U,
                                             status->q0_1_level ? 1U : 0U);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 6U,
                                             status->camera_light_on ? 1U : 0U);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 7U,
                                             (uint8_t)status->q0_0_gpio);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 8U,
                                             (uint8_t)status->q0_1_gpio);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 9U,
                                             (uint8_t)status->camera_light_gpio);
    }
    if (status->initialized) {
        flags |= 1U;
    }
    if (status->state == AUX_IO_STATE_DEAD_TIME) {
        flags |= 2U;
    }
    if (status->last_error != AUX_IO_OK) {
        flags |= 4U;
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u8(response->payload, length, 10U,
                                             (uint8_t)flags);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_u32(response->payload, length, 11U,
                                              status->dead_time_remaining_ms);
    }
    if (ret == HOST_PROTOCOL_OK) {
        ret = host_protocol_payload_write_i32(response->payload, length, 15U,
                                              (int32_t)status->last_error);
    }
    return ret;
}

void host_aux_service_init(struct host_aux_service *service,
                           struct aux_io *io)
{
    if (service == NULL) {
        return;
    }
    memset(service, 0, sizeof(*service));
    service->io = io;
}

bool host_aux_service_is_command(uint8_t command)
{
    switch (command) {
    case HOST_PROTOCOL_CMD_AUX_FORWARD:
    case HOST_PROTOCOL_CMD_AUX_REVERSE:
    case HOST_PROTOCOL_CMD_AUX_STOP:
    case HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET:
    case HOST_PROTOCOL_CMD_GET_AUX_STATUS:
        return true;
    default:
        return false;
    }
}

int host_aux_service_handle(struct host_aux_service *service,
                            const struct host_protocol_frame *request,
                            uint32_t now_ms,
                            struct host_protocol_frame *response,
                            bool *has_response)
{
    struct aux_io_status status;
    uint16_t result;
    uint8_t light;
    int ret;

    if (service == NULL || request == NULL || response == NULL ||
        has_response == NULL) {
        return HOST_PROTOCOL_ERR_INVALID_ARGUMENT;
    }
    if (!host_aux_service_is_command(request->command)) {
        *has_response = false;
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
    if (host_protocol_validate_frame(request) != HOST_PROTOCOL_OK ||
        request->type != HOST_PROTOCOL_TYPE_REQUEST) {
        *has_response = false;
        return HOST_PROTOCOL_ERR_INVALID_PAYLOAD;
    }

    host_protocol_frame_init(response, HOST_PROTOCOL_TYPE_RESPONSE,
                             request->sequence, request->command, 0U);
    *has_response = true;

    if (service->io == NULL) {
        return set_result(response, HOST_PROTOCOL_RESULT_NOT_CONFIGURED);
    }

    if (service->vehicle_control_attached &&
        (request->command == HOST_PROTOCOL_CMD_AUX_FORWARD ||
         request->command == HOST_PROTOCOL_CMD_AUX_REVERSE ||
         request->command == HOST_PROTOCOL_CMD_AUX_STOP))
        return set_result(response, HOST_PROTOCOL_RESULT_NOT_SUPPORTED);

    switch (request->command) {
    case HOST_PROTOCOL_CMD_AUX_FORWARD:
        ret = aux_io_set_motion_request(service->io, true, false, now_ms);
        if (ret == AUX_IO_OK) {
            ret = aux_io_update(service->io, now_ms);
        }
        result = map_aux_result(ret);
        return set_result(response, result);
    case HOST_PROTOCOL_CMD_AUX_REVERSE:
        ret = aux_io_set_motion_request(service->io, false, true, now_ms);
        if (ret == AUX_IO_OK) {
            ret = aux_io_update(service->io, now_ms);
        }
        result = map_aux_result(ret);
        return set_result(response, result);
    case HOST_PROTOCOL_CMD_AUX_STOP:
        ret = aux_io_set_motion_request(service->io, false, false, now_ms);
        if (ret == AUX_IO_OK) {
            ret = aux_io_update(service->io, now_ms);
        }
        result = map_aux_result(ret);
        return set_result(response, result);
    case HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET:
        ret = host_protocol_payload_read_u8(request->payload,
                                            request->payload_length,
                                            0U, &light);
        if (ret != HOST_PROTOCOL_OK) {
            return ret;
        }
        ret = aux_io_set_camera_light(service->io, light != 0U);
        return set_result(response, map_aux_result(ret));
    case HOST_PROTOCOL_CMD_GET_AUX_STATUS:
        ret = aux_io_get_status(service->io, now_ms, &status);
        if (ret != AUX_IO_OK) {
            return set_result(response, map_aux_result(ret));
        }
        return set_status_response(response, &status);
    default:
        *has_response = false;
        return HOST_PROTOCOL_ERR_INVALID_COMMAND;
    }
}

