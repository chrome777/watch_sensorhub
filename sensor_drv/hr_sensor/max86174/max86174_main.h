#ifndef __MAX86174_MAIN_H__
#define __MAX86174_MAIN_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef VITASYNC_PPG_CHANNELS_USED
#define VITASYNC_PPG_CHANNELS_USED (1)      ///< 实际使用的 PPG 通道数
#endif

#ifndef VITASYNC_SENSOR_CH
#define VITASYNC_SENSOR_CH (6)              ///< 传感器通道总数 (PPG + IMU)
#endif

#ifndef VITASYNC_SENSOR_SAMPLES
#define VITASYNC_SENSOR_SAMPLES (100)       ///< 每帧采样点数 (对应 1 秒 @ 100Hz)
#endif

typedef void (*vitasync_algo_feed_ppg_f32_func)(
    const float ppg[VITASYNC_SENSOR_SAMPLES][VITASYNC_SENSOR_CH],
    uint8_t led_level,
    uint32_t seq);

typedef void (*vitasync_algo_feed_imu_f32_func)(
    const float imu[VITASYNC_SENSOR_SAMPLES][VITASYNC_SENSOR_CH],
    uint32_t seq);

void vitasync_algo_feed_ppg_f32_register(vitasync_algo_feed_ppg_f32_func cb);
void vitasync_algo_feed_imu_f32_register(vitasync_algo_feed_imu_f32_func cb);

#define ACC_MAX_NUM    60

#define AFE_I2C_ADDRESS         0x6A //0x6B    /* 7-bit I2C address; datasheet includes the read/write bit */

#define AFE_FIFO_SIZE           256
#define NUM_BYTES_PER_SAMPLE    3
#define NUM_STATUS_REGS         2

#define NUM_FRAMES_PER_INT      1
#define NUM_MEAS_PER_FRAME      3    /* number of enabled measurments */
#define NUM_PPG_PER_MEAS        2    /* number of enabled PPG channels */
#define NUM_SAMPLES_PER_INT     NUM_FRAMES_PER_INT*NUM_MEAS_PER_FRAME*NUM_PPG_PER_MEAS    /* number of samples in FIFO that generates a FIFO_A_FULL interrupt */

extern SensorDevice max86174_hr;
extern SensorDevice max86174_spo2;
extern SensorDevice max86174_offbody;

int max86174_i2c_write(uint8_t slave_addr, uint8_t addr, const uint8_t *data, size_t size);
int max86174_i2c_read(uint8_t slave_addr, uint8_t addr, uint8_t *data, size_t size);

#ifdef __cplusplus
}
#endif
#endif
