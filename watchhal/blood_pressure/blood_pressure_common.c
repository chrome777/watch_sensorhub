#include "blood_pressure.h"
#include "blood_pressure_common.h"
#include "board_config.h"

#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)

static uint8_t bp_change_flag;

void set_bp_change_flag(uint8_t flag)
{
    bp_change_flag = flag;
}

uint8_t get_bp_change_flag(void)
{
    return bp_change_flag;
}

static void update_bp_max_min_per_hour(uint16_t sbp_val, uint16_t dbp_val, uint32_t timestamp)
{
    /*hour ui */
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(timestamp), &rtc_curr);

    int current_hour = rtc_curr.tm_hour;
    int min_index = rtc_curr.tm_min / BP_DETAILS_PERIOD;
    int tmp_index = (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY + current_hour;

    if (oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].sbp_min == 0) {
        oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].sbp_min = sbp_val;
    }

    if (sbp_val != 0 && sbp_val < oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].sbp_min) {
        oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].sbp_min = sbp_val;
    }
    else if (sbp_val > oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].sbp_max) {
        oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].sbp_max = sbp_val;
    }

    if (oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].dbp_min == 0) {
        oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].dbp_min = dbp_val;
    }

    if (dbp_val != 0 && dbp_val < oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].dbp_min) {
        oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].dbp_min = dbp_val;
    }
    else if (dbp_val > oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].dbp_max) {
        oneday_bp_data.bp_data_details[tmp_index].details_value[min_index].dbp_max = dbp_val;
    }
}

static void update_bp_today_max_min_value(uint16_t sbp_val, uint16_t dbp_val)
{
    if (0 == sbp_val || 0 == dbp_val) {
        return;
    }

    if (sbp_val > oneday_bp_data.blood_pressure_today_up_lower_val.sbp_max) {
        oneday_bp_data.blood_pressure_today_up_lower_val.sbp_max = sbp_val;
    }

    if (0 == oneday_bp_data.blood_pressure_today_up_lower_val.sbp_min) {
        oneday_bp_data.blood_pressure_today_up_lower_val.sbp_min = sbp_val;
    }
    else if (sbp_val < oneday_bp_data.blood_pressure_today_up_lower_val.sbp_min) {
        oneday_bp_data.blood_pressure_today_up_lower_val.sbp_min = sbp_val;
    }

    if (dbp_val > oneday_bp_data.blood_pressure_today_up_lower_val.dbp_max) {
        oneday_bp_data.blood_pressure_today_up_lower_val.dbp_max = dbp_val;
    }

    if (0 == oneday_bp_data.blood_pressure_today_up_lower_val.dbp_min) {
        oneday_bp_data.blood_pressure_today_up_lower_val.dbp_min = dbp_val;
    }
    else if (dbp_val < oneday_bp_data.blood_pressure_today_up_lower_val.dbp_min) {
        oneday_bp_data.blood_pressure_today_up_lower_val.dbp_min = dbp_val;
    }
}

void falcon_process_bp_data(uint32_t timestamp, uint16_t sbp, uint16_t dbp)
{
    if (bp_today_value_init_flag == 0) {
        bp_today_value_init();
        bp_today_value_init_flag = 1;
    }

    update_bp_max_min_per_hour(sbp, dbp, timestamp);
    update_bp_today_max_min_value(sbp, dbp);
    oneday_bp_data.sbp_avg = running_avg_update(oneday_bp_data.bp_avg_cnt, oneday_bp_data.sbp_avg, (float)sbp);
    oneday_bp_data.dbp_avg = running_avg_update(oneday_bp_data.bp_avg_cnt, oneday_bp_data.dbp_avg, (float)dbp);
    oneday_bp_data.bp_avg_cnt++;
    oneday_bp_data.last_timestamp = timestamp;
    oneday_bp_data.last_sbp = sbp;
    oneday_bp_data.last_dbp = dbp;
    set_bp_change_flag(1);
}

#endif
