#ifndef __SENSORHUB_I2C_CONFIG_H__
#define __SENSORHUB_I2C_CONFIG_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

void sensor_i2c_ref_count_init(void);
I2C_UNIT get_sensor_i2c_index(SensorTag tag);
void sensor_open_i2c_pin_config_func(SensorTag tag, uint8_t on);
void sensor_i2c_recovery(SensorTag tag);
void sensor_i2c0_pin_reset(void);
void sensor_i2c1_pin_reset(void);
void sensor_i2c2_pin_reset(void);
void sensor_i2c3_pin_reset(void);
//void sensor_i2c_pin_init(void);

#ifdef __cplusplus
}
#endif

#endif
