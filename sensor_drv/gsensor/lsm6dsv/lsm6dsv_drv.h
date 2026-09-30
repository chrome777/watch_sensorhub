#ifndef __LSM6DSV_DRV_H__
#define __LSM6DSV_DRV_H__

#include "sensor.h"
#include "lsm6dsv_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LSM6DSV_FORWARD_SLAVE_ADDR  0x6a

/*
 * The FIFO watermark register is 8-bit.  Keep the framework-facing maximum
 * at 128 entries so SensorDevice data_buf sizing and one-shot FIFO transfers
 * never exceed what this adapter can safely expose in a single read.
 */
#define LSM6DSV_FIFO_MAX             128

gsensor_support_hardware_info_t *get_lsm6dsv_hardware_info(void);
stmdev_ctx_t *get_lsm6dsv_stmdev_ctx(void);
uint8_t get_lsm6dsv_has_inited(void);
uint16_t get_lsm6dsv_accel_sample_range(SensorDevice *dev);

extern SensorDevice lsm6dsv_accel_sensor;
extern SensorDevice lsm6dsv_gyro_sensor;
extern const SensorHardWareInfo lsm6dsv_hw_info;

#ifdef __cplusplus
}
#endif

#endif /* __LSM6DSV_DRV_H__ */
