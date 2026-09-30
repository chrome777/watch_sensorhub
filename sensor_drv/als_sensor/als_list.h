#ifndef ALS_LIST_H
#define ALS_LIST_H

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#define ALS_TIMER_PERIOD    100

int als_sensor_drv_init(void);
bool als_sensor_power_on(int ctl);
void als_sensor_get_power_info(void *arg);

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
