#ifndef __SENSORHUB_RPC_CLIENT_H__
#define __SENSORHUB_RPC_CLIENT_H__

#include "sensor_types.h"
#include "sensor_service.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensorhub_rpc_client_send(uint32_t func_id, void *data, size_t size);
int sensorhub_rpc_client_send_recv(uint32_t func_id, void *in_data, size_t in_size, void *out_data, size_t out_size);
int sensorhub_rpc_send_data(uint32_t type, uint32_t count, char *data, uint32_t data_size, void *ap_callback_address);
void sensorhub_rpc_send_dataset(uint32_t dat_type, uint32_t sensortype, char *uuid_str, uint32_t from_time, uint32_t to_time, uint32_t algo_timestamp, uint32_t mode, uint32_t state, uint32_t read_size, uint32_t data_size, char *data);
int sensorhub_rpc_sync_sleep_frame(const void *frame);
int sensorhub_rpc_sync_sleep_end(void);
void sensorhub_rpc_enter_sleep_cb(uint32_t status);
void sensorhub_rpc_end_sleep_cb(uint32_t status);
void sensorhub_rpc_client_init(void);
int sensorhub_rpc_send_compass_calibration_data(void *data);
void sensorhub_rpc_awake_ap(void);
void sensorhub_rpc_sensor_power(uint16_t tag, uint32_t on);
void sensorhub_rpc_send_debug_data(char *data, uint32_t data_size);
void sensorhub_rpc_send_oneday_sensor_data(uint16_t tag, char *data, uint32_t data_size);
void sensorhub_rpc_send_buffer_data(char *data, uint32_t data_size);
void sensorhub_rpc_send_sleep_input_data(uint32_t data_size, char *data);
void sensorhub_rpc_send_ag_raw_data(uint32_t data_size, char *data);
void sensorhub_rpc_send_abnormal_data(uint32_t tag, uint32_t timestamp, uint32_t data);

#ifdef __cplusplus
}
#endif
#endif
