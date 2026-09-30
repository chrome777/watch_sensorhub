#ifndef     _CT7117_DRIVE_H
#define     _CT7117_DRIVE_H

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#define CT7117_I2C_ADDR             0x48

//Registers Address
#define CT7117_REG_TEMP             0x00    //temp_data[15:8] [7:0]
#define CT7117_REG_CONFIG           0x01    //temp_config
#define CT7117_REG_LOW_TEMP_SET     0x02
#define CT7117_REG_HIGH_TEMP_SET    0x03
#define CT7117_REG_PID              0x07  //manufacture ID

#define CT7117_CHIP_ID              0x59

#define CT7117_CR_00_25             0x00    /* Conversion Rate = 0.25Hz */
#define CT7117_CR_01_00             0x01    /* Conversion Rate = 1Hz */
#define CT7117_CR_04_00             0x02    /* Conversion Rate = 4Hz*/
#define CT7117_CR_08_00             0x03    /* Conversion Rate = 8Hz */

extern SensorDevice ct7117_tpsensor;

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
