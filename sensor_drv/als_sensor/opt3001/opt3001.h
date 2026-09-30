#ifndef _OPT3001_H_
#define _OPT3001_H_

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#define OPT3001_FORWARD_SLAVE_ADDR    0x45

#define OPT3001_MANUFACTURER_ID_REG   0x7E
#define OPT3001_DEVICE_ID_REG         0x7F

#define OPT3001_RESULT_REG            0x00
#define OPT3001_CONFIG_REG            0x01
#define OPT3001_LOW_LIMIT_REG         0x02
#define OPT3001_HIGH_LIMIT_REG        0x03

#define OPT3001_FULL_SCALE_RANGE_VALUE      0xC << 12

#define OPT3001_CONVERSION_100_MS           0x0 << 11
#define OPT3001_CONVERSION_800_MS           0x1 << 11

#define OPT3001_SHUTDOWN_MODE               0x0 << 9
#define OPT3001_SINGLE_SHOT_MODE            0x1 << 9
#define OPT3001_CONTINUOUS_CONVERSIONS_MODE 0x2 << 9

#define OPT3001_ONE_FAULT_COUNT_VALUE        0x0
#define OPT3001_TWO_FAULT_COUNT_VALUE        0x1
#define OPT3001_FOUR_FAULT_COUNT_VALUE       0x2
#define OPT3001_EIGHT_FAULT_COUNT_VALUE      0x3

extern SensorDevice opt3001_als_sensor;


#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
