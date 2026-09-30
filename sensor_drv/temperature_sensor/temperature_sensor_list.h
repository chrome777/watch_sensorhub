#ifndef _TEMPERATURE_SENSOR_LIST_H_
#define _TEMPERATURE_SENSOR_LIST_H_

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

int tps_sensor_drv_init(void);
bool temperature_sensor_power_on(int ctl);
void temp_sensor_get_power_info(void *arg);

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
