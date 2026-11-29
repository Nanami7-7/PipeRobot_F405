#ifndef HOST_AUX_SERVICE_H
#define HOST_AUX_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "aux_io.h"
#include "host_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Immediate, non-motor handling for AUX_FORWARD..GET_AUX_STATUS. */
struct host_aux_service {
    bool vehicle_control_attached;
    struct aux_io *io;
};

void host_aux_service_init(struct host_aux_service *service,
                           struct aux_io *io);
bool host_aux_service_is_command(uint8_t command);

/*
 * Handle one validated request.  The response is always immediate for a
 * configured service; has_response is false only for invalid arguments or an
 * unrecognized command.  The caller owns the transport queueing decision.
 */
int host_aux_service_handle(struct host_aux_service *service,
                            const struct host_protocol_frame *request,
                            uint32_t now_ms,
                            struct host_protocol_frame *response,
                            bool *has_response);

#ifdef __cplusplus
}
#endif

#endif /* HOST_AUX_SERVICE_H */
