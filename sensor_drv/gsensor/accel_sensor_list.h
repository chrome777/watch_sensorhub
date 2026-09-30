#ifndef __ACCEL_SENSOR_LIST_H
#define __ACCEL_SENSOR_LIST_H

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif  /* __cplusplus */

int accel_sensor_drv_init(void);
int step_sensor_drv_init(void);
int gyro_sensor_drv_init(void);
int orientation_sensor_drv_init(void);
int wakeup_sensor_drv_init(void);
#ifdef USE_PPG_ACCEL
int ppg_accel_sensor_drv_init(void);
#endif
#ifdef CONFIG_GSENSOR_USE_SPI
sensor_spi_info_t *gsensor_spi_info_get(void);
#endif

#ifdef __cplusplus
}
#endif  /* __cplusplus */

#endif
