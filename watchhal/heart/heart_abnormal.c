#include "heart.h"
#include "heart_cal.h"
#include "heart_common.h"
#include "heart_abnormal.h"

#ifdef USE_HR_ALGO

static uint8_t abnormal_hr_cnt;
static abnormal_hr_t abnormal_hr;
static uint32_t hr_original_period;
static MEASURE_STATE_T last_abnormal_state;

void init_hr_abnormal_param(void *data, uint32_t size)
{
    memcpy(&abnormal_hr, data, size);
}

static void reset_hr_abnoarml_state(void)
{
    lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&hr_original_period);
    hr_original_period = 0;
    last_abnormal_state = NORMAL_STATE;
    abnormal_hr_cnt = 0;
}

static void falcon_process_abnormal_hr_data(uint32_t timestamp, uint8_t hr, MEASURE_STATE_T abnormal_state)
{
    printf("%s, hr thr:[%d, %d], period:[%u, %u].\n", __func__, abnormal_hr.hr_high_thr, abnormal_hr.hr_low_thr, abnormal_hr.hr_abnormal_24h_period, hr_original_period);
    printf("%s, last_abnormal_state:%d, abnormal_hr_cnt:%d, current:[%u, %d, %d].\n", __func__, last_abnormal_state, abnormal_hr_cnt, timestamp, hr, abnormal_state);
    if (NORMAL_STATE == abnormal_state) {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_hr_abnoarml_state();
        }
        else {
            return;
        }
    }
    else  {
        if (last_abnormal_state != abnormal_state) {
            last_abnormal_state = abnormal_state;
            abnormal_hr_cnt = 0;
            if (hr_original_period == 0) {
                hr_original_period = get_heart_rate_24h_period();
            }
            lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&abnormal_hr.hr_abnormal_24h_period);
        }
        else {
            abnormal_hr_cnt++;
            if (abnormal_hr_cnt >= abnormal_hr.hr_abnormal_cnt_thr) {
                //report UI
                report_abnormal_data(TAG_HEART, timestamp, (uint32_t)hr);
                reset_hr_abnoarml_state();
            }
        }
    }
}

void falcon_judge_abnormal_hr_data(uint32_t timestamp, uint8_t hr)
{
    if (abnormal_hr.hr_high_thr == 0 || abnormal_hr.hr_low_thr == 0 || abnormal_hr.hr_abnormal_24h_period == 0) {
        return;
    }
    if (abnormal_hr.hr_abnormal_cnt_thr == 0) {
        abnormal_hr.hr_abnormal_cnt_thr = ABNORMAL_HR_MEASURE_MAX_TIMES;
    }

    if (hr > abnormal_hr.hr_high_thr) {
        falcon_process_abnormal_hr_data(timestamp, hr, OVER_HIGH_THR_STATE);
    }
    else if (hr < abnormal_hr.hr_low_thr) {
        falcon_process_abnormal_hr_data(timestamp, hr, UNDER_LOW_THR_STATE);
    }
    else {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_hr_abnoarml_state();
        }
    }
}

#endif
