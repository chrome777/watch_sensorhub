#ifndef __KX122_DRV_H__
#define __KX122_DRV_H__

#include "sensor.h"
#include <stdbool.h>

#include "kx122_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* INT1 悬空，INT2 接 MAX86174A TRIG，均不注册 MCU GPIO 中断。
 */
#ifndef KX122_UNUSED_GPIO
#define KX122_UNUSED_GPIO              0
#endif

#define KX122_FORWARD_SLAVE_ADDR      0x1F

/* KX122 硬件 FIFO 为 2048 字节，16-bit XYZ 每组 6 字节。
 * 软件统一使用此上限；Framework 的 data_buf 必须能容纳相应数量。
 */
#define KX122_FIFO_MAX                255

#ifndef KX122_DEFAULT_POLLING_PERIOD_MS
#define KX122_DEFAULT_POLLING_PERIOD_MS 100
#endif

/* INC5.PWSEL2[1:0]：INT2 脉冲宽度选择编码。 */
#define KX122_INT2_PULSE_50US          0
#define KX122_INT2_PULSE_1_ODR         1
#define KX122_INT2_PULSE_2_ODR         2
#define KX122_INT2_PULSE_4_ODR         3
#define KX122_INT2_PULSE_MAX           KX122_INT2_PULSE_4_ODR

typedef struct {
    bool active_high;
    uint8_t pulse_width; /* 寄存器编码 */
} kx122_ppg_sync_config_t;

typedef struct {
    bool enabled;
    bool accel_powered;
    bool faulted;
    uint32_t actual_millihz;
    uint64_t period_ns;
    kx122_ppg_sync_config_t config;
} kx122_ppg_sync_status_t;


uint16_t get_kx122_accel_sample_range(SensorDevice *dev);

/* PPG侧统一通过 sensor_control() 调用，不直接访问 KX122 内部函数。 */
extern SensorDevice kx122_accel_sensor;

#ifdef __cplusplus
}
#endif

#endif /* __KX122_DRV_H__ */
