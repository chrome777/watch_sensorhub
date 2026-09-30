#ifndef __SENSOR_ALGO_ACCEL_GYRO_MAG_H__
#define __SENSOR_ALGO_ACCEL_GYRO_MAG_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_accel_tsrb_init(Sensor_Item *item);
void sensor_gyro_tsrb_init(Sensor_Item *item);
void sensor_mag_tsrb_init(Sensor_Item *item);

#ifdef __cplusplus
}
#endif
#endif
