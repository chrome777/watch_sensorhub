#ifndef __HAL_HEART_H__
#define __HAL_HEART_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensor_board_private.h"
#include "sensorhub_common_interface.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "heart_cal.h"
#include "heart_common.h"

#if defined(USE_HR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

typedef struct {
    uint8_t today_min;
    uint8_t today_max;
    uint8_t now_heartRateVal;
    uint8_t static_hr_high_thr;
    uint8_t static_hr_low_thr;
    float hr_avg;
    uint32_t hr_avg_cnt;
    uint32_t d_rest;
    uint32_t d_warmup;
    uint32_t d_fatburn;
    uint32_t d_aerobic;
    uint32_t d_anaerobic;
    uint32_t d_maximum;
    uint32_t g_heartrate_pre_timestamp;
    uint32_t g_heartrate_now_timestamp;
    data_details_per_hour detailsValue[CACHE_DATA_IN_DAYS * HOUR_DATA_IN_ONE_DAY];
    data_max_min_per_hour bestValue[HOUR_DATA_IN_ONE_DAY];
} oneday_hr_data_t;

extern oneday_hr_data_t oneday_hr_data;

void *get_hr_oneday_data(void);
uint32_t get_hr_oneday_data_size(void);
void reset_heart_rate_today_data(void);
void falcon_save_24h_heart_rate_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);

#endif
#endif
