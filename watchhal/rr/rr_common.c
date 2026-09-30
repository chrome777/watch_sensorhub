#include "falcon_config.h"
#include "board_config.h"
#if defined(USE_RR_ALGO) && defined(USE_CONFIG_24H_MONITOR)
#include "rr.h"
#include "rr_common.h"

static uint8_t rr_change_flag;

void set_rr_change_flag(uint8_t flag)
{
    rr_change_flag = flag;
}

uint8_t get_rr_change_flag(void)
{
    return rr_change_flag;
}

static void update_rr_max_min_per_hour(uint32_t rr_val, uint32_t timestamp)
{
    /*hour ui */
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(timestamp), &rtc_curr);

    int current_hour = rtc_curr.tm_hour;

    if (oneday_rr_data.rr_24_val[current_hour].hour_min == 0) {
        oneday_rr_data.rr_24_val[current_hour].hour_min = rr_val;
    }

    if (rr_val != 0 && rr_val < oneday_rr_data.rr_24_val[current_hour].hour_min) {
        oneday_rr_data.rr_24_val[current_hour].hour_min = rr_val;
    }
    else if (rr_val > oneday_rr_data.rr_24_val[current_hour].hour_max) {
        oneday_rr_data.rr_24_val[current_hour].hour_max = rr_val;
    }
}

static void update_rr_today_max_min_value(uint32_t rr_val)
{
    if (0 == rr_val) {
        return;
    }

    if (rr_val > oneday_rr_data.today_rr_up_lower_val.max) {
        oneday_rr_data.today_rr_up_lower_val.max = rr_val;
    }

    if (0 == oneday_rr_data.today_rr_up_lower_val.min) {
        oneday_rr_data.today_rr_up_lower_val.min = rr_val;
    }
    else if (rr_val < oneday_rr_data.today_rr_up_lower_val.min) {
        oneday_rr_data.today_rr_up_lower_val.min = rr_val;
    }
}

void falcon_process_rr_data(uint32_t timestamp, uint32_t value)
{
    if (rr_today_value_init_flag == 0) {
        rr_today_value_init();
        rr_today_value_init_flag = 1;
    }

    oneday_rr_data.rr_val = value;
    oneday_rr_data.rr_now_timestamp = timestamp;

    update_rr_max_min_per_hour(value, timestamp);
    update_rr_today_max_min_value(value);
    set_rr_change_flag(1);
}

#endif
