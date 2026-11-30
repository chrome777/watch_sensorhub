
#ifndef __HAL_BLOOD_PRESSURE_ABNORMAL_H__
#define __HAL_BLOOD_PRESSURE_ABNORMAL_H__

#include "falcon_config.h"
#include "sensor_service.h"
#include "sensorhub_private.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "sensor_board_api.h"

#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)

typedef struct __attribute__((packed)) {
    uint16_t tag;
    uint8_t bp_abnormal_cnt_thr;
    uint8_t sbp_high_thr;
    uint8_t sbp_low_thr;
    uint8_t dbp_high_thr;
    uint8_t dbp_low_thr;
    uint32_t bp_abnormal_24h_period;
} abnormal_bp_t;

void init_bp_abnormal_param(void *data, uint32_t size);
void falcon_judge_abnormal_bp_data(uint32_t timestamp, uint8_t sbp, uint8_t dbp);

#endif

#endif
