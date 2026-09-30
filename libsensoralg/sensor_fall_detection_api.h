#ifndef __SENSOR_FALL_DETECTION_API_H__
#define __SENSOR_FALL_DETECTION_API_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_algo_fall_detection_init_api(SensorType type);
void sensor_algo_fall_detection_tsrb_init(Sensor_Item *item);
void sensor_algo_fall_detection_cleanup_api(SensorType type);
void sensor_algo_fall_detection_process_api(SensorType type, void *data, uint32_t size);
uint32_t sensor_algo_fall_detection_need_barometer(void);

#ifdef __cplusplus
}
#endif

#endif  // __SENSOR_FALL_DETECTION_API_H__
