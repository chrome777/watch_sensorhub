#ifndef __SENSORHUB_INTERFACE_H__
#define __SENSORHUB_INTERFACE_H__

#include "sensor_service.h"
#include "sensor_types.h"
#include "sensorhub.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

int _sensor_hal_sensors_request(void **req_handle, SensorType type, int odr, int period, Sensor_Callback func, void *user_data, uint8_t always_on_flag, int sensor_request_item, uint32_t save_raw_data);
int _sensor_hal_sensors_release(void *req_handle, SensorType type);
int _sensor_hal_sensors_release_all(SensorType type);
uint32_t _sensor_hal_get_sensor_data(void *data, size_t size, SensorType *type,
                                     enum sensor_axis_type_t *axis, struct sensor_dat_point_t *points, size_t count,
                                     size_t *points_filled, uint8_t flag);
uint32_t get_need_count(void *data, size_t size);

void sensorhub_set_lcd_status(bool lcd_status);
bool sensorhub_get_lcd_status(void);
void sensorhub_set_ambient_flag(bool flag);
bool sensorhub_get_ambient_flag(void);
void sensorhub_set_ambient_mode_enable(bool enable);
bool sensorhub_get_ambient_mode_enable(void);
bool sensorhub_set_health_steps_show_status(bool status);
bool sensorhub_get_health_steps_show_status(void);
void sensor_set_wear_check_enable(uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif
