#ifndef __HAL_HEART_COMMON_H__
#define __HAL_HEART_COMMON_H__

#if defined(USE_HR_ALGO) && defined(USE_CONFIG_24H_MONITOR)
#define HR_DETAILS_PERIOD        10    //min
#define HR_DETAILS_CNT_PER_HOUR  (60 / HR_DETAILS_PERIOD)
#define HR_CNT_IN_ONE_DETAIL     2

typedef struct {
    uint32_t hour_max;
    uint32_t hour_min;
} data_max_min_per_hour;

typedef struct {
    data_max_min_per_hour details_value[HR_DETAILS_CNT_PER_HOUR];
} data_details_per_hour;

void falcon_process_heart_rate_data(uint32_t timestamp, uint8_t value);
void set_hr_change_flag(uint8_t flag);
uint8_t get_hr_change_flag(void);

#endif

#endif
