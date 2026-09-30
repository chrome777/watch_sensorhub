#ifndef _UV_LIST_H_
#define _UV_LIST_H_

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#define UV_TIMER_PERIOD    1000

int uv_sensor_drv_init(void);
bool uv_sensor_power_on(int ctl);
void uv_sensor_get_power_info(void *arg);

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
