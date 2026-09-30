#ifndef _NST112_DRIVE_H_
#define _NST112_DRIVE_H_

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#define NST112_I2C_ADDR             0x4A
#define NST112_CHIP_ID              0x00

//Registers Address
#define NST112_REG_TEMP             0x00    //temp_data[15:8] [7:0]
#define NST112_REG_CONFIG           0x01    //temp_config
#define NST112_REG_LOW_TEMP_SET     0x02
#define NST112_REG_HIGH_TEMP_SET    0x03

extern SensorDevice nst112_tpsensor;

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
