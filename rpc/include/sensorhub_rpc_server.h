#ifndef __SENSORHUB_RPC_SERVER_H__
#define __SENSORHUB_RPC_SERVER_H__

#include "sensor_types.h"
#include "sensor_service.h"
#include "sasos.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RPC_RESPONSE_EVENT,
    RPC_EVENT_MAX,
} rpc_event_t;

void sensorhub_rpc_server_init(void);
// week define
int  sensorhub_rpc_response_handle_custom(uint32_t func_id, const void *req_data, size_t size, reply_data_t *reply_data);
void sensorhub_rpc_request_shutdown_custom(void);

#ifdef __cplusplus
}
#endif
#endif
