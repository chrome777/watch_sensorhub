#ifndef __SENSOR_COMPASS_API_H__
#define __SENSOR_COMPASS_API_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_algo_compass_init_api(SensorType type);
void sensor_algo_compass_tsrb_init(Sensor_Item *item);
void sensor_algo_compass_clean_up_api(SensorType type);
void sensor_algo_compass_process_api(SensorType type, void *data, uint32_t size);

void sensor_algo_compass_data_get(uint8_t *cali_flag, float *yaw);
void sensor_algo_compass_enable(uint8_t enable);

#ifdef __cplusplus
}
#endif
#endif
