#ifndef __PAH8112ES_H__
#define __PAH8112ES_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif
void pah8112es_algo_init(SensorType type);
void pah8112es_algo_process(SensorType type, SensorDevice *dev);
int heartrate_algo_result_register(void *cb);
void pah8112es_algo_stop(SensorType type);
void set_cur_heart_rate_sensor(SensorTag tag);

#ifdef __cplusplus
}
#endif
#endif
