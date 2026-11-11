
#ifndef __HAL_BLOOD_PRESSURE_H__
#define __HAL_BLOOD_PRESSURE_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"

#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)

typedef void (*blood_pressure_update_ui_cb_t)(uint16_t sbp_val, uint16_t dbp_val);

#define FALCON_MIN(A, B)       ((A) < (B) ? (A) : (B))
#define FALCON_MAX(A, B)       ((A) > (B) ? (A) : (B))

#define BP_VAL_CALLBACK_TIME_RETRY_TIMES (7)

typedef struct {
    uint16_t sbp_max;
    uint16_t sbp_min;
    uint16_t dbp_max;
    uint16_t dbp_min;
} bp_upper_lower_value_t;

#define SBP_WARNING_LOW_VAL  90
#define SBP_WARNING_HIGH_VAL 140
#define DBP_WARNING_LOW_VAL  60
#define DBP_WARNING_HIGH_VAL 90
#define BP_ERROR_HIGH_VALUE  300
#define BP_ERROR_LOW_VALUE   20

#define BP_DETAILS_PERIOD        30    //min
#define BP_DETAILS_CNT_PER_HOUR  (60 / BP_DETAILS_PERIOD)
#define BP_CNT_IN_ONE_DETAIL     4

typedef struct {
    bp_upper_lower_value_t details_value[BP_DETAILS_CNT_PER_HOUR];
} bp_data_details_per_hour;

typedef struct {
    bp_upper_lower_value_t blood_pressure_today_up_lower_val;
    bp_data_details_per_hour bp_data_details[CACHE_DATA_IN_DAYS * HOUR_DATA_IN_ONE_DAY];
    bp_upper_lower_value_t blood_pressure_24_val[HOUR_DATA_IN_ONE_DAY];
    uint32_t bp_avg_cnt;
    float sbp_avg;
    float dbp_avg;
    uint32_t last_timestamp;
    uint16_t last_sbp;
    uint16_t last_dbp;
    uint16_t sbp_high_thr;
    uint16_t sbp_low_thr;
    uint16_t dbp_high_thr;
    uint16_t dbp_low_thr;
} oneday_bp_data_t;

extern oneday_bp_data_t oneday_bp_data;
extern uint8_t bp_today_value_init_flag;

void *get_bp_oneday_data(void);
uint32_t get_bp_oneday_data_size(void);
void reset_blood_pressure_today_data(void);
void falcon_save_24h_blood_pressure_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
void reset_blood_pressure_val_callback_times_and_value(void);
void bp_today_value_init(void);
void wt_update_blood_pressure_val(SensorType sensor_type,
                                  struct sensor_dat_point_t *points,
                                  size_t count);

#endif

#endif
