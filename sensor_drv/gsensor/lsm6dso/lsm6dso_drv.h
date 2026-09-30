#ifndef __LSM6DSO_DRV_H__
#define __LSM6DSO_DRV_H__

#include "sensor.h"
#include "lsm6dso_reg.h"

#ifdef __cpluplus
extern "C" {
#endif

typedef union {
    int16_t i16bit[3];
    uint8_t u8bit[6];
} axis3bit16_t;

#define LSM6DSO_FIFO_MAX    256 /* max fifo siz 9KB */

#define LSM6DSO_FORWARD_SLAVE_ADDR           0x6A

/** Device Identification (Who am I) **/
#define LSM6DSO_ID                           0x6C

/* func: get lsm6dso的硬件支持信息结构体指针地址 */
gsensor_support_hardware_info_t *get_lsm6dso_hardware_info(void);

/* func: 获取gsensor的通信操作函数 */
stmdev_ctx_t *get_stmdev_ctx(void);

/* 不同的c文件使用extern引用同一个硬件信息结构体节省空间，
 * 当编译静态库的时候需要注意结构体实体是否存在。
*/
extern SensorDevice lsm6dso_gyro_sensor;
extern SensorDevice lsm6dso_accel_sensor;
extern const SensorHardWareInfo lsm6dso_hw_info;

uint8_t get_l6smdso_has_inited(void);

/* func: 根据设定的采样范围转换lsm6dso 采样范围的寄存器数值 */
uint16_t get_lsm6dso_accel_sample_range(SensorDevice *dev);

#ifdef __cpluplus
}
#endif
#endif
