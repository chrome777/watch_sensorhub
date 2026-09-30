#ifndef __LSM6DSO_ORIENTATION_H__
#define __LSM6DSO_ORIENTATION_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LSM6DSO_ORIENTATION_ROTATE_0_DEGREE   0
#define LSM6DSO_ORIENTATION_ROTATE_90_DEGREE  90
#define LSM6DSO_ORIENTATION_ROTATE_180_DEGREE 180
#define LSM6DSO_ORIENTATION_ROTATE_270_DEGREE 270

extern SensorDevice lsm6dso_orientation_sensor;

#ifdef __cplusplus
}
#endif

#endif
