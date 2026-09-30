#ifndef __HAL_BLOOD_GLUCOSE_H__
#define __HAL_BLOOD_GLUCOSE_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"

#if defined(USE_BG_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_GLUCOSE)

typedef void (*blood_glucose_update_ui_cb_t)(float bg_val);

#define FALCON_MIN(A, B)       ((A) < (B) ? (A) : (B))
#define FALCON_MAX(A, B)       ((A) > (B) ? (A) : (B))

#define BG_VAL_CALLBACK_TIME_RETRY_TIMES (7)

typedef struct {
    uint32_t timestamp;
    uint8_t last_dining_hour;
    uint8_t last_dining_minute;
    float real_value;
    float measured_value;
} __packed bg_modeling_info_t;

typedef struct {
    float bg_max;
    float bg_min;
} bg_upper_lower_value_t;

#define BG_WARNING_LOW_VAL   3.5f
#define BG_WARNING_HIGH_VAL  8.3f
#define BG_ERROR_HIGH_VALUE  15.0f
#define BG_ERROR_LOW_VALUE   3.0f

typedef struct {
    float bg_val;
    bg_upper_lower_value_t blood_glucose_today_up_lower_val;
    bg_upper_lower_value_t blood_glucose_24_val[25];
} oneday_bg_data_t;

extern oneday_bg_data_t oneday_bg_data;
extern uint8_t bg_today_value_init_flag;

void reset_repeat_time(void);

void *get_bg_oneday_data(void);
uint32_t get_bg_oneday_data_size(void);
void reset_blood_glucose_today_data(void);
bg_modeling_info_t *get_bg_modeling_info(void);
void set_bg_modeling_info(bg_modeling_info_t *info);
void reset_bg_modeling_info(void);
void falcon_save_24h_blood_glucose_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
void reset_blood_glucose_val_callback_times_and_value(void);
void bg_today_value_init(void);
void wt_update_blood_glucose_val(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
#endif

#endif
