#ifndef _hx3918_MAIN_H_
#define _hx3918_MAIN_H_

#include "sensor.h"
#include "hr_sensor_list.h"

#ifdef USE_HR_SENSOR_HX3918

#include <stdint.h>
#include <stdbool.h>
#include "hx3918.h"

#define HX3918_SLAVE_ADDR                0x44
#define HX3918_CHIP_ID                   0x27

extern SensorDevice hx3918_hr;
extern SensorDevice hx3918_spo2;
extern SensorDevice hx3918_hrv;
extern SensorDevice hx3918_pressure;
extern SensorDevice hx3918_cali;
extern SensorDevice hx3918_offbody;

extern int16_t hx3918_agc_task_id;

typedef enum {
    MSG_AGC_TIMER_HANDLE,
    MSG_GSENSOR_TIMER_HANDLE
} hx3918_agc_timer_msg_code_t;

typedef struct
{
    short AXIS_X; /**< holds x-axis acceleration data sign extended. Range -512 to 511. */
    short AXIS_Y; /**< holds y-axis acceleration data sign extended. Range -512 to 511. */
    short AXIS_Z; /**< holds z-axis acceleration data sign extended. Range -512 to 511. */
} AxesRaw_t;

typedef struct {
    uint8_t count;
    int32_t green_data[32];
    int32_t red_data[16];
    int32_t ir_data[16];
    int32_t s_buf[64];
    int32_t sar_data;
    uint8_t green_cur;
    uint8_t red_cur;
    uint8_t ir_cur;
    uint8_t green_offset;
    uint8_t red_offset;
    uint8_t ir_offset;
}ppg_sensor_data_t;

typedef struct hx3918_ppg_data_s {
    ppg_sensor_data_t *ppg_data;
    int16_t gsen_fifo_x_send[32];
    int16_t gsen_fifo_y_send[32];
    int16_t gsen_fifo_z_send[32];
} hx3918_ppg_data_t;

#endif
#endif
