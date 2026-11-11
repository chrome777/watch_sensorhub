#ifndef __HAL_OXYGEN_H__
#define __HAL_OXYGEN_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "oxygen_common.h"

#if defined (USE_SPO2_ALGO) && defined (USE_CONFIG_24H_MONITOR)

#define FALCON_MIN(A, B)       ((A) < (B) ? (A) : (B))
#define FALCON_MAX(A, B)       ((A) > (B) ? (A) : (B))

#define SPO2_VAL_CALLBACK_TIME_RETRY_TIMES (7)

#define SPO2_WARNING_VAL  89
#define SPO2_ERROR_VAL    80
#define SPO2_MAX_VAL      100

#define SPO2_DETAILS_PERIOD        30    //min
#define SPO2_DETAILS_CNT_PER_HOUR  (60 / SPO2_DETAILS_PERIOD)
#define SPO2_CNT_IN_ONE_DETAIL     2

typedef struct {
    uint32_t max;
    uint32_t min;
} upper_lower_value_t;

typedef struct {
    upper_lower_value_t details_value[SPO2_DETAILS_CNT_PER_HOUR];
} spo2_data_details_per_hour;

typedef enum {
    OXYGEN_OVER_MEMS_FLAG_STILL     = 0,
    OXYGEN_OVER_MEMS_FLAG_SLIGHTLY  = 1,
    OXYGEN_OVER_MEMS_FLAG_BIG_MOVE  = 2,
    OXYGEN_OVER_MEMS_FLAG_INFLUENCE = 3,//influence
} oxygen_over_mems_flag;

typedef enum {
    OXYGEN_MONITOR_SUCCESS,
    OXYGEN_MONITOR_INVALID,
    OXYGEN_MONITOR_FAIL,
    OXYGEN_MONITOR_FAIL_BIG_MOVE,   //over_mems_flag = 2
    OXYGEN_MONITOR_FAIL_INFLUENCE,  //over_mems_flag = 3
    OXYGEN_MONITOR_KEEP_STILL,      //over_mems_flag = 1
    OXYGEN_MONITOR_FAIL_X_NO_TOUCH, //spo2 = -1
    OXYGEN_MONITOR_FAIL_X_TIME_OUT, //spo2 = -2
    OXYGEN_MONITOR_LOW_VAL,
} oxygen_minitor_result;

typedef struct {
    uint8_t oxygen_val;
    uint8_t oxygen_high_thr;
    uint8_t oxygen_low_thr;
    uint32_t oxygen_now_timestamp;
    upper_lower_value_t today_up_lower_val;
    spo2_data_details_per_hour spo2_data_details[CACHE_DATA_IN_DAYS * HOUR_DATA_IN_ONE_DAY];
    upper_lower_value_t oxygen_24_val[HOUR_DATA_IN_ONE_DAY];
} oneday_spo2_data_t;

extern oneday_spo2_data_t oneday_spo2_data;
extern uint8_t oxygen_today_value_init_flag;

void spo2_today_value_init(void);
void *get_spo2_oneday_data(void);
uint32_t get_spo2_oneday_data_size(void);
void reset_oxygen_today_data(void);
void falcon_save_24h_oxygen_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
void reset_oxygen_val_callback_times_and_value(void);
void wt_update_oxygen_val(SensorType sensor_type,
                          struct sensor_dat_point_t *points,
                          size_t count);

#endif
#endif
