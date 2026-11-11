
#ifndef __HAL_SENSORHUB_TASK_H__
#define __HAL_SENSORHUB_TASK_H__

#include "falcon_config.h"
#include "sensorhub_private.h"
#include "sensor.h"

#ifdef USE_CONFIG_24H_MONITOR

#define U_INT32_MAX (4294967295)
#define FALCON_ALWAY_ACTIVE_TIMER_PERIOD_LOW (1 * 60 * 60)
#define FALCON_ALWAY_ACTIVE_TIMER_PERIOD_MID (1 * 60)
#define FALCON_ALWAY_ACTIVE_TIMER_PERIOD_HIGH (1 * 5)
#define MS_IN_ONE_DAY                   (86400000)
#define SEC_IN_ONE_DAY                  (86400)
#define CACHE_DATA_IN_DAYS              (2)
#define HOUR_DATA_IN_ONE_DAY            (24)

#define ABNORMAL_MEASURE_MAX_TIMES       3
#define ABNORMAL_HR_MEASURE_MAX_TIMES    10

typedef enum {
    NORMAL_STATE,
    DANGER_STATE,
    SLIGHT_STATE,
    OVER_HIGH_THR_STATE,
    UNDER_LOW_THR_STATE,
} MEASURE_STATE_T;

void init_hr_sensor_rb(void);
void save_data_to_rb(int16_t sensor_type, struct sensor_dat_point_t *points, uint32_t cnt);
void wt_report_buffer_data(void);

void *wt_get_sensor_one_day_data(uint32_t tag);
uint32_t wt_get_sensor_one_day_data_size(uint32_t tag);
void wt_sync_sensor_one_day_data(uint32_t tag, void *data, uint32_t size);
void wt_reset_sensor_oneday_data(void);
void wt_send_oneday_sensor_data(uint32_t tag);
void wt_send_all_oneday_sensor_data(void);
void set_abnormal_param(uint32_t tag, void *data, uint32_t size);
void report_abnormal_data(uint32_t tag, uint32_t timestamp, uint32_t data);

#endif

#endif
