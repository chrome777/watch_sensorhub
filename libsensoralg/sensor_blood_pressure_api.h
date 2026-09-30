#ifndef __BLOOD_PRESSURE_API_H__
#define __BLOOD_PRESSURE_API_H__

#include "sensor_algo_api.h"

#ifdef __cplusplus
extern "C" {
#endif


void sensor_algo_blood_pressure_init_api(SensorType type);
void sensor_algo_blood_pressure_tsrb_init(Sensor_Item *item);
void sensor_algo_blood_pressure_clean_up_api(SensorType type);
void sensor_algo_blood_pressure_process_api(SensorType type, void *data, uint32_t size);

#ifdef __cplusplus
}
#endif
#endif  // __BLOOD_PRESSURE_API_H__

