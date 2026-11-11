#include "heart.h"
#include "blood_pressure.h"
#include "blood_pressure_common.h"
#include "blood_pressure_abnormal.h"

#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)

static uint8_t abnormal_bp_cnt;
static abnormal_bp_t abnormal_bp;
static uint32_t bp_original_period;
static MEASURE_STATE_T last_abnormal_state;

void init_bp_abnormal_param(void *data, uint32_t size)
{
    memcpy(&abnormal_bp, data, size);
}

static void reset_bp_abnoarml_state(void)
{
    lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&bp_original_period);
    bp_original_period = 0;
    last_abnormal_state = NORMAL_STATE;
    abnormal_bp_cnt = 0;
}

static void falcon_process_abnormal_bp_data(uint32_t timestamp, uint8_t sbp, uint8_t dbp, MEASURE_STATE_T abnormal_state)
{
    printf("%s, bp thr:[%d, %d, %d, %d], period:[%u, %u].\n", __func__, abnormal_bp.sbp_high_thr, abnormal_bp.sbp_low_thr, abnormal_bp.dbp_high_thr, abnormal_bp.dbp_low_thr, abnormal_bp.bp_abnormal_24h_period, bp_original_period);
    printf("%s, last_abnormal_state:%d, abnormal_bp_cnt:%d, current:[%u, %d, %d, %d].\n", __func__, last_abnormal_state, abnormal_bp_cnt, timestamp, sbp, dbp, abnormal_state);

    if (NORMAL_STATE == abnormal_state) {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_bp_abnoarml_state();
        }
        else {
            return;
        }
    }
    else  {
        if (last_abnormal_state != abnormal_state) {
            last_abnormal_state = abnormal_state;
            abnormal_bp_cnt = 0;
            if (bp_original_period == 0) {
                bp_original_period = get_blood_pressure_24h_period();
            }
            lasting_24h_task_send_event(FALCON_SENSORHUB_SET_24H_PERIOD, (void *)&abnormal_bp.bp_abnormal_24h_period);
        }
        else {
            abnormal_bp_cnt++;
            if (abnormal_bp_cnt >= abnormal_bp.bp_abnormal_cnt_thr) {
                //report UI
                report_abnormal_data(TAG_BP, timestamp, ((uint32_t)sbp << 16) | dbp);
                reset_bp_abnoarml_state();
            }
        }
    }
}

void falcon_judge_abnormal_bp_data(uint32_t timestamp, uint8_t sbp, uint8_t dbp)
{
    if (abnormal_bp.sbp_high_thr == 0 || abnormal_bp.sbp_low_thr == 0 || abnormal_bp.dbp_high_thr == 0 || abnormal_bp.dbp_low_thr == 0 || abnormal_bp.bp_abnormal_24h_period == 0) {
        return;
    }
    if (abnormal_bp.bp_abnormal_cnt_thr == 0) {
        abnormal_bp.bp_abnormal_cnt_thr = ABNORMAL_MEASURE_MAX_TIMES;
    }

    if (sbp >= abnormal_bp.sbp_high_thr || dbp >= abnormal_bp.dbp_high_thr) {
        falcon_process_abnormal_bp_data(timestamp, sbp, dbp, OVER_HIGH_THR_STATE);
    }
    else if (sbp <= abnormal_bp.sbp_low_thr || dbp <= abnormal_bp.sbp_low_thr) {
        falcon_process_abnormal_bp_data(timestamp, sbp, dbp, UNDER_LOW_THR_STATE);
    }
    else {
        if (last_abnormal_state != NORMAL_STATE) {
            reset_bp_abnoarml_state();
        }
    }
}


#endif
