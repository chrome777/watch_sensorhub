#ifndef _BAROMETRIC_SENSOR_LIST_H_
#define _BAROMETRIC_SENSOR_LIST_H_

#include "sensor.h"
#include "sensorhub_rpc.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#define BAROMETER_CALIBRATE_RETRY_COUNT     3

#define ONE_DAY_S      (24 * 60 * 60)

#define SEA_LEVEL_PRESSURE_VALUE_DEFAULT   1013.25f

#define BARO_PRESSURE_MAX_HPA        1100 /* 全世界最大历史极限气压值为1085hpa */
#define BARO_PRESSURE_MIN_HPA        300  /* 珠穆朗玛峰的气压约330hpa */

int baro_sensor_drv_init(void);
bool barosensor_power_on(int ctl);
void barosensor_get_power_info(void *arg);
/*func: 计算海拔高度值 */
float barosensor_calculate_altitude(float p);

/* func: 更新mcu发过来的标准气压值到全局变量中去 */
void sensorhub_update_air_pressure_value(rpc_shub_air_pressure_data_t *data);

/* func: 计算环境空气压力和传感器读值的差值得出offset值并将该值返回存在arg指向的内存中 */
int32_t calculate_baro_offset_value(SensorDevice *dev, uint32_t ambient_air_pressure, void *arg);

/* func: 得到传感器校准的offset值 */
int32_t get_baro_offset_value(void);

/* func: 重新开机时设置传感器校准的offset值 */
void set_baro_offset_value(int32_t value);

#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
