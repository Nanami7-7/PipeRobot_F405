#include <stdio.h>
#include <string.h>

#include "host_aux_service.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); return 1; \
} } while (0)

struct gpio_mock { bool level; int writes; int fail; };

static int gpio_write(void *context, bool level)
{
    struct gpio_mock *mock = (struct gpio_mock *)context;
    ++mock->writes;
    if (mock->fail) return -1;
    mock->level = level;
    return 0;
}

static void request(struct host_protocol_frame *frame, uint16_t sequence,
                    uint8_t command)
{
    host_protocol_frame_init(frame, HOST_PROTOCOL_TYPE_REQUEST, sequence,
                             command, 0U);
}

int main(void)
{
    struct gpio_mock q0_0 = {0}, q0_1 = {0}, light = {0};
    struct aux_io_config config = {
        { &q0_0, gpio_write }, { &q0_1, gpio_write }, { &light, gpio_write }
    };
    struct aux_io io;
    struct host_aux_service service;
    struct host_protocol_frame req, resp;
    struct aux_io_status status;
    bool has_response = false;
    uint16_t result;

    CHECK(aux_io_init(&io, &config) == AUX_IO_OK);
    host_aux_service_init(&service, &io);

    request(&req, 1U, HOST_PROTOCOL_CMD_AUX_FORWARD);
    CHECK(host_aux_service_handle(&service, &req, 10U, &resp,
                                  &has_response) == HOST_PROTOCOL_OK);
    CHECK(has_response);
    CHECK(host_protocol_validate_frame(&resp) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(resp.payload, resp.payload_length,
                                         0U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_OK);
    CHECK(q0_0.level && !q0_1.level);

    request(&req, 2U, HOST_PROTOCOL_CMD_AUX_REVERSE);
    CHECK(host_aux_service_handle(&service, &req, 20U, &resp,
                                  &has_response) == HOST_PROTOCOL_OK);
    CHECK(q0_0.level == false && q0_1.level == false);
    CHECK(aux_io_get_status(&io, 20U, &status) == AUX_IO_OK);
    CHECK(status.state == AUX_IO_STATE_DEAD_TIME);

    request(&req, 3U, HOST_PROTOCOL_CMD_GET_AUX_STATUS);
    CHECK(host_aux_service_handle(&service, &req, 50U, &resp,
                                  &has_response) == HOST_PROTOCOL_OK);
    CHECK(resp.payload_length == HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH);
    CHECK(host_protocol_validate_frame(&resp) == HOST_PROTOCOL_OK);

    request(&req, 4U, HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET);
    req.payload_length = HOST_PROTOCOL_CAMERA_LIGHT_SET_REQUEST_LENGTH;
    req.payload[0] = 1U;
    CHECK(host_aux_service_handle(&service, &req, 60U, &resp,
                                  &has_response) == HOST_PROTOCOL_OK);
    CHECK(light.level);

    /* A missing mapping is reported without driving a guessed pin. */
    host_aux_service_init(&service, NULL);
    request(&req, 5U, HOST_PROTOCOL_CMD_AUX_STOP);
    CHECK(host_aux_service_handle(&service, &req, 70U, &resp,
                                  &has_response) == HOST_PROTOCOL_OK);
    CHECK(host_protocol_payload_read_u16(resp.payload, resp.payload_length,
                                         0U, &result) == HOST_PROTOCOL_OK);
    CHECK(result == HOST_PROTOCOL_RESULT_NOT_CONFIGURED);

    puts("host aux service tests passed");
    return 0;
}
