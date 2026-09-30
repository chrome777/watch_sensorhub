#ifndef __LSM6DSO_WEAKEUP_H__
#define __LSM6DSO_WEAKEUP_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LSM6DSO_WAKEUP_EVENT_VALUE           1

/* LSM6DSOX_WAKEUP_THRESHOLD_VALUE与LSM6DSOX_WAKEUP_DUR_THRESHOLD_VALUE的值变为0表示关闭wakeup事件监测 */
#define LSM6DSOX_WAKEUP_DISABLE_VALUE        0

/* activity的加速度delta变量超过该阈值触发wakeup事件 */
#define LSM6DSOX_WAKEUP_THRESHOLD_VALUE      1

/* activity的时间持续超过该阈值触发wakeup事件 */
#define LSM6DSOX_WAKEUP_DUR_THRESHOLD_VALUE  1

extern SensorDevice lsm6dso_wakeup_sensor;

#ifdef __cplusplus
}
#endif

#endif
