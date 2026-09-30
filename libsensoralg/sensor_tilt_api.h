#ifndef __SENSOR_TILT_API_H__
#define __SENSOR_TILT_API_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ALGO_EVENT_HAND_UP    1
#define ALGO_EVENT_LIGHT_OFF  2

void sensor_algo_tilt_init_api(SensorType type);
void sensor_algo_tilt_tsrb_init(Sensor_Item *item);
void sensor_algo_tilt_clean_up_api(SensorType type);
void sensor_algo_tilt_process_api(SensorType type, void *data, uint32_t size);
bool watch_get_lcd_status(void);// from lv_watch

#ifdef __cplusplus
}
#endif
#endif  // __SENSOR_TILT_API_H__
