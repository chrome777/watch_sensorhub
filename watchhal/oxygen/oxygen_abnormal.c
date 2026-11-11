#include "board_config.h"
#include "sensor_board_private.h"
#include "oxygen_common.h"
#include "oxygen_abnormal.h"
#include "oxygen.h"

#ifdef USE_SPO2_ALGO

static uint8_t abnormal_spo2_cnt;
static abnormal_spo2_t abnormal_spo2;
static uint32_t spo2_original_period;
static MEASURE_STATE_T last_abnormal_state;

void init_spo2_abnormal_param(void *data, uint32_t size)
{
    memcpy(&abnormal_spo2, data, size);
}

static void reset_spo2_abnoarml_state(void)
{
    lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&spo2_original_period);
    spo2_original_period = 0;
    last_abnormal_state = NORMAL_STATE;
    abnormal_spo2_cnt = 0;
}

static void falcon_process_abnormal_spo2_data(uint32_t timestamp, uint8_t spo2, MEASURE_STATE_T abnormal_state)
{
    printf("%s, spo2 thr:[%d, %d, %d], period:[%u, %u].\n", __func__, abnormal_spo2.spo2_danger_thr, abnormal_spo2.spo2_slight_high_thr, abnormal_spo2.spo2_slight_low_thr, abnormal_spo2.spo2_abnormal_24h_period, spo2_original_period);
    printf("%s, last_abnormal_state:%d, abnormal_spo2_cnt:%d, current:[%u, %d, %d].\n", __func__, last_abnormal_state, abnormal_spo2_cnt, timestamp, spo2, abnormal_state);

    if (NORMAL_STATE == abnormal_state) {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_spo2_abnoarml_state();
        }
        else {
            return;
        }
    }
    else  {
        if (last_abnormal_state != abnormal_state) {
            last_abnormal_state = abnormal_state;
            abnormal_spo2_cnt = 0;
            if (spo2_original_period == 0) {
                spo2_original_period = get_oxygen_24h_period();
            }
            lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&abnormal_spo2.spo2_abnormal_24h_period);
        }
        else {
            abnormal_spo2_cnt++;
            if (abnormal_spo2_cnt >= abnormal_spo2.spo2_abnormal_cnt_thr) {
                //report UI
                report_abnormal_data(TAG_SPO2, timestamp, (uint32_t)spo2);
                reset_spo2_abnoarml_state();
            }
        }
    }
}

void falcon_judge_abnormal_spo2_data(uint32_t timestamp, uint8_t spo2)
{
    if (abnormal_spo2.spo2_danger_thr == 0 || abnormal_spo2.spo2_slight_high_thr == 0 || abnormal_spo2.spo2_slight_low_thr == 0 || abnormal_spo2.spo2_abnormal_24h_period == 0) {
        return;
    }
    if (abnormal_spo2.spo2_abnormal_cnt_thr == 0) {
        abnormal_spo2.spo2_abnormal_cnt_thr = ABNORMAL_MEASURE_MAX_TIMES;
    }

    if (spo2 <= abnormal_spo2.spo2_danger_thr) {
        falcon_process_abnormal_spo2_data(timestamp, spo2, DANGER_STATE);
    }
    else if (spo2 <= abnormal_spo2.spo2_slight_high_thr && spo2 >= abnormal_spo2.spo2_slight_low_thr) {
        falcon_process_abnormal_spo2_data(timestamp, spo2, SLIGHT_STATE);
    }
    else {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_spo2_abnoarml_state();
        }
    }
}

#endif
