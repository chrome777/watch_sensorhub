#include "falcon_config.h"
#include "board_config.h"
#if defined(USE_BG_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_GLUCOSE)
#include "blood_glucose.h"
#include "blood_glucose_common.h"

static uint8_t bg_change_flag;

void set_bg_change_flag(uint8_t flag)
{
    bg_change_flag = flag;
}

uint8_t get_bg_change_flag(void)
{
    return bg_change_flag;
}

static void update_bg_max_min_per_hour(float bg_val, uint32_t timestamp)
{
    /*hour ui */
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(timestamp), &rtc_curr);

    int current_hour = rtc_curr.tm_hour;

    if (oneday_bg_data.blood_glucose_24_val[current_hour].bg_min == 0) {
        oneday_bg_data.blood_glucose_24_val[current_hour].bg_min = bg_val;
    }

    if (bg_val != 0 && bg_val < oneday_bg_data.blood_glucose_24_val[current_hour].bg_min) {
        oneday_bg_data.blood_glucose_24_val[current_hour].bg_min = bg_val;
    }
    else if (bg_val > oneday_bg_data.blood_glucose_24_val[current_hour].bg_max) {
        oneday_bg_data.blood_glucose_24_val[current_hour].bg_max = bg_val;
    }
}

static void update_bg_today_max_min_value(float bg_val)
{
    if (0 == bg_val) {
        return;
    }

    if (bg_val > oneday_bg_data.blood_glucose_today_up_lower_val.bg_max) {
        oneday_bg_data.blood_glucose_today_up_lower_val.bg_max = bg_val;
    }

    if (0 == oneday_bg_data.blood_glucose_today_up_lower_val.bg_min) {
        oneday_bg_data.blood_glucose_today_up_lower_val.bg_min = bg_val;
    }
    else if (bg_val < oneday_bg_data.blood_glucose_today_up_lower_val.bg_min) {
        oneday_bg_data.blood_glucose_today_up_lower_val.bg_min = bg_val;
    }
}

void falcon_process_bg_data(uint32_t timestamp, float value)
{
    if (bg_today_value_init_flag == 0) {
        bg_today_value_init();
        bg_today_value_init_flag = 1;
    }

    update_bg_max_min_per_hour(value, timestamp);
    update_bg_today_max_min_value(value);
    set_bg_change_flag(1);
}

#endif
