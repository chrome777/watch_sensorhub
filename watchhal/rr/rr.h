#ifndef __HAL_RR_H__
#define __HAL_RR_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "heart.h"
#include "oxygen.h"

#if defined(USE_RR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

#define RR_VAL_CALLBACK_TIME_RETRY_TIMES (7)

typedef struct {
    uint8_t rr_val;
    uint32_t rr_now_timestamp;
    upper_lower_value_t today_rr_up_lower_val;
    data_max_min_per_hour rr_24_val[HOUR_DATA_IN_ONE_DAY];
} oneday_rr_data_t;

extern oneday_rr_data_t oneday_rr_data;
extern uint8_t rr_today_value_init_flag;

void *get_rr_oneday_data(void);
uint32_t get_rr_oneday_data_size(void);
void reset_rr_today_data(void);
void falcon_save_24h_rr_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
void reset_rr_val_callback_times_and_value(void);
void rr_today_value_init(void);
void wt_update_rr_val(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count);
#endif

#endif
