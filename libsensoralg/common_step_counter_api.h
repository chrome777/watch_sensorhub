#ifndef __COMMON_STEP_COUNTER_API_H__
#define __COMMON_STEP_COUNTER_API_H__

#include "sensorhub.h"
#include "sensorhub_interface.h"
#ifndef SENSOR_HUB_APP
#include "step_counter_algo_api.h"
#else
#include "libsensoralg_rom.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

void common_algo_step_init(SensorType type);
void common_algo_step_clean_up(SensorType type);
void common_algo_step_process(SensorType type, void *data, uint32_t size);
void common_algo_step_counter_out(void *data);
void common_algo_step_detector_out(int32_t data);
void common_algo_step_tsrb_init(Sensor_Item *item);
void common_step_counter_device_register(SensorDevice *dev);
void common_sync_step_statistics(uint32_t step);
void common_algo_step_send_to_app_at_once(void);
bool is_sport_running(SensorType type);
uint32_t common_algo_get_period_for_callback(void);
void common_sync_step_to_algo(uint32_t step);


#ifdef __cplusplus
}
#endif

#endif  // SENSOE_STEP_COUNTER_INTERFACE_H_
