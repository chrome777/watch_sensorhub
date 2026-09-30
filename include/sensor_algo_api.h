#ifndef __SENSOR_ALGO_API__
#define __SENSOR_ALGO_API__

#include "sensor.h"
#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_algo_init_func(SensorType type);
void sensor_algo_process_func(SensorType type, void *data, uint32_t size);
void sensor_algo_clean_up_func(SensorType type);
void sensor_algo_reinit_func(SensorType type);
void sensor_algo_tsrb_init(SensorType type, Sensor_Item *item);

/* func: reset一些算法避免调整gsensor轴向影响算法输出 */
void sensor_algo_reset_module_by_adjusts_gsensor_axis_direction(void);

#ifdef __cplusplus
}
#endif
#endif
