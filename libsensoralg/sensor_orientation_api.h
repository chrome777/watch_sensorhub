#ifndef __SENSOR_ORIENTATION_API_H__
#define __SENSOR_ORIENTATION_API_H__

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

void sensor_orientation_device_register(SensorDevice *dev);
void sensor_algo_orientation_init(SensorType type);
void sensor_algo_orientation_tsrb_init(Sensor_Item *item);
void sensor_algo_orientation_clean_up(SensorType type);
void sensor_algo_orientation_process(SensorType type, void *data, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif
