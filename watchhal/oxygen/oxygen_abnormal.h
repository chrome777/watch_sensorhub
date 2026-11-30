#ifndef __HAL_OXYGEN_ABNORMAL_H__
#define __HAL_OXYGEN_ABNORMAL_H__

#include "sensor_board_api.h"

#ifdef USE_SPO2_ALGO

typedef struct __attribute__((packed)) {
    uint16_t tag;
    uint8_t spo2_abnormal_cnt_thr;
    uint8_t spo2_danger_thr;
    uint8_t spo2_slight_high_thr;
    uint8_t spo2_slight_low_thr;
    uint32_t spo2_abnormal_24h_period;
} abnormal_spo2_t;

void init_spo2_abnormal_param(void *data, uint32_t size);
void falcon_judge_abnormal_spo2_data(uint32_t timestamp, uint8_t spo2);

#endif

#endif
