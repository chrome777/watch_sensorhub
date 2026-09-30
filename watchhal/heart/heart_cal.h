#ifndef __HAL_HEART_CAL_H__
#define __HAL_HEART_CAL_H__

#include "heart_common.h"
#if defined(USE_HR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

void init_max_min(uint32_t ori_max, uint32_t ori_min, uint32_t *max, uint32_t *min);
void update_max_min(uint32_t last_max, uint32_t last_min, uint32_t *max, uint32_t *min);
void cal_max_min(uint32_t val, uint32_t *max, uint32_t *min);
void cal_heart_rate_details_per_hour(uint32_t val, data_details_per_hour *details_value, sensor_rtc_time rtc_curr);
void cal_oneday_zone(uint32_t second);
void cal_oneday_reset_average(uint8_t heartRateVal);

#endif

#endif
