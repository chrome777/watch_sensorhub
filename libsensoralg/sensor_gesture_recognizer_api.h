#ifndef __SENSOR_GESTURE_RECOGNIZER_API_H__
#define __SENSOR_GESTURE_RECOGNIZER_API_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_algo_gesture_recognizer_init_api(SensorType type);
void sensor_algo_gesture_recognizer_tsrb_init(Sensor_Item *item);
void sensor_algo_gesture_recognizer_clean_up_api(SensorType type);
void sensor_algo_gesture_recognizer_process_api(SensorType type, void *data, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif  // __SENSOR_GESTURE_RECOGNIZER_API_H__
