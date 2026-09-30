#ifndef VAD_SENSOR_H
#define VAD_SENSOR_H

#include <stdint.h>

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

/* 7-bit slave address. */
#define VAD_I2C_SLAVE_ADDR          0x20

/* VAD result register: 0x4000C01C, transmitted MSB first. */
#define VAD_RESULT_REG_ADDR         0x4000C01C
#define VAD_REG_ADDR_LEN            4
#define VAD_REG_DATA_LEN            4

/* One VAD interrupt corresponds to one result register read. */
#define VAD_SENSOR_FIFO_MAX         10

int vad_sensor_read_raw(uint32_t *raw);

extern SensorDevice vad_sensor;

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif /* VAD_SENSOR_H */
