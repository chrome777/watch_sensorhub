#ifndef __HAL_HRV_H__
#define __HAL_HRV_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "heart.h"
#include "oxygen.h"

#if defined(USE_HRV_ALGO) && defined(USE_CONFIG_24H_MONITOR)

#define HRV_VAL_CALLBACK_TIME_RETRY_TIMES (1)

typedef struct {
    uint8_t hrv_val;
    uint32_t hrv_now_timestamp;
    upper_lower_value_t today_hrv_up_lower_val;
    data_max_min_per_hour hrv_24_val[HOUR_DATA_IN_ONE_DAY];
} oneday_hrv_data_t;

extern oneday_hrv_data_t oneday_hrv_data;
extern uint8_t hrv_today_value_init_flag;

void *get_hrv_oneday_data(void);
uint32_t get_hrv_oneday_data_size(void);
void reset_hrv_today_data(void);
void falcon_save_24h_hrv_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
void reset_hrv_val_callback_times_and_value(void);
void hrv_today_value_init(void);
void wt_update_hrv_val(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
#endif

#endif
