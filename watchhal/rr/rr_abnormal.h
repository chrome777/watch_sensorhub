
#ifndef __HAL_RR_ABNORMAL_H__
#define __HAL_RR_ABNORMAL_H__

#include "falcon_config.h"
#include "sensor_board_api.h"
#ifdef USE_RR_ALGO

typedef struct __attribute__((packed)) {
    uint16_t tag;
    uint8_t rr_abnormal_cnt_thr;
    uint8_t rr_high_thr;
    uint8_t rr_low_thr;
    uint32_t rr_abnormal_24h_period;
} abnormal_rr_t;

void init_rr_abnormal_param(void *data, uint32_t size);
void falcon_judge_abnormal_rr_data(uint32_t timestamp, uint8_t rr);

#endif

#endif
