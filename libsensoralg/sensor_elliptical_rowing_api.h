#ifndef __ELLIPTICAL_ROWING_API_H__
#define __ELLIPTICAL_ROWING_API_H__

#include "sensor_algo_api.h"

#ifdef __cplusplus
extern "C" {
#endif


void sensor_algo_elliptical_rowing_init_api(SensorType type);
void sensor_algo_elliptical_rowing_tsrb_init(Sensor_Item *item);
void sensor_algo_elliptical_rowing_clean_up_api(SensorType type);
void sensor_algo_elliptical_rowing_process_api(SensorType type, void *data, uint32_t size);

#ifdef __cplusplus
}
#endif
#endif  // __ELLIPTICAL_ROWING_API_H__
