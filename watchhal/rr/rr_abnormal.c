#include "falcon_config.h"
#include "board_config.h"
#ifdef USE_RR_ALGO
#include "rr.h"
#include "rr_common.h"
#include "rr_abnormal.h"

static uint8_t abnormal_rr_cnt;
static abnormal_rr_t abnormal_rr;
static uint32_t rr_original_period;
static MEASURE_STATE_T last_abnormal_state;

void init_rr_abnormal_param(void *data, uint32_t size)
{
    memcpy(&abnormal_rr, data, size);
}

static void reset_rr_abnoarml_state(void)
{
    lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&rr_original_period);
    rr_original_period = 0;
    last_abnormal_state = NORMAL_STATE;
    abnormal_rr_cnt = 0;
}

static void falcon_process_abnormal_rr_data(uint32_t timestamp, uint8_t rr, MEASURE_STATE_T abnormal_state)
{
    printf("%s, rr thr:[%d, %d], period:[%u, %u].\n", __func__, abnormal_rr.rr_high_thr, abnormal_rr.rr_low_thr, abnormal_rr.rr_abnormal_24h_period, rr_original_period);
    printf("%s, last_abnormal_state:%d, abnormal_rr_cnt:%d, current:[%u, %d, %d].\n", __func__, last_abnormal_state, abnormal_rr_cnt, timestamp, rr, abnormal_state);
    if (NORMAL_STATE == abnormal_state) {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_rr_abnoarml_state();
        }
        else {
            return;
        }
    }
    else  {
        if (last_abnormal_state != abnormal_state) {
            last_abnormal_state = abnormal_state;
            abnormal_rr_cnt = 0;
            if (rr_original_period == 0) {
                rr_original_period = get_rr_24h_period();
            }
            lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&abnormal_rr.rr_abnormal_24h_period);
        }
        else {
            abnormal_rr_cnt++;
            if (abnormal_rr_cnt >= abnormal_rr.rr_abnormal_cnt_thr) {
                //report UI
                report_abnormal_data(TAG_RR, timestamp, (uint32_t)rr);
                reset_rr_abnoarml_state();
            }
        }
    }
}

void falcon_judge_abnormal_rr_data(uint32_t timestamp, uint8_t rr)
{
    if (abnormal_rr.rr_high_thr == 0 || abnormal_rr.rr_low_thr == 0 || abnormal_rr.rr_abnormal_24h_period == 0) {
        return;
    }
    if (abnormal_rr.rr_abnormal_cnt_thr == 0) {
        abnormal_rr.rr_abnormal_cnt_thr = ABNORMAL_MEASURE_MAX_TIMES;
    }

    if (rr > abnormal_rr.rr_high_thr) {
        falcon_process_abnormal_rr_data(timestamp, rr, OVER_HIGH_THR_STATE);
    }
    else if (rr < abnormal_rr.rr_low_thr) {
        falcon_process_abnormal_rr_data(timestamp, rr, UNDER_LOW_THR_STATE);
    }
    else {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_rr_abnoarml_state();
        }
    }
}

#endif
