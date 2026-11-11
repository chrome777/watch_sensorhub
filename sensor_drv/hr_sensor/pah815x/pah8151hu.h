#ifndef __PAH8151HU_H__
#define __PAH8151HU_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ACC_MAX_NUM    60

#define PPG_SAMPLE_20HZ            20
#define PPG_SAMPLE_25HZ            25
#define PPG_SAMPLE_50HZ            50
#define PPG_SAMPLE_100HZ           100
#define PPG_SAMPLE_200HZ           200

#define PPG_FIFO_WATERMARK_20HZ    20
#define PPG_FIFO_WATERMARK_25HZ    25
#define PPG_FIFO_WATERMARK_50HZ    25
#define PPG_FIFO_WATERMARK_100HZ   50
#define PPG_FIFO_WATERMARK_200HZ   50

extern SensorDevice pah8151hu_hr;
extern SensorDevice pah8151hu_spo2;
extern SensorDevice pah8151hu_glu;
extern SensorDevice pah8151hu_bp;
extern SensorDevice pah8151hu_offbody;
extern SensorDevice pah8151hu_press;
extern SensorDevice pah8151hu_rr;
extern SensorDevice pah8151hu_rri;
extern SensorDevice pah8151hu_cali;
extern SensorDevice pah8151hu_hrv;
extern SensorDevice pah8151hu_leak;

int pah8151hu_i2c_write(uint8_t addr, const uint8_t *data, size_t size);
int pah8151hu_i2c_read(uint8_t addr, uint8_t *data, size_t size);

#ifdef __cplusplus
}
#endif
#endif
