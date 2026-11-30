#ifndef __HAL_HEART_ABNORMAL_H__
#define __HAL_HEART_ABNORMAL_H__

#include "sensor_board_api.h"

#ifdef USE_HR_ALGO

typedef struct __attribute__((packed)) {
    uint16_t tag;
    uint8_t hr_abnormal_cnt_thr;
    uint8_t hr_high_thr;
    uint8_t hr_low_thr;
    uint32_t hr_abnormal_24h_period;
} abnormal_hr_t;

void init_hr_abnormal_param(void *data, uint32_t size);
void falcon_judge_abnormal_hr_data(uint32_t timestamp, uint8_t hr);

#endif

#endif
