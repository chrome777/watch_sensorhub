#ifndef __SENSOR_TWOTAP_DETECTION_API_H__
#define __SENSOR_TWOTAP_DETECTION_API_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_algo_twotap_detection_init_api(SensorType type);
void sensor_algo_twotap_detection_tsrb_init(Sensor_Item *item);
void sensor_algo_twotap_detection_clean_up_api(SensorType type);
void sensor_algo_twotap_detection_process_api(SensorType type, void *data, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif  // __SENSOR_TWOTAP_DETECTION_API_H__
