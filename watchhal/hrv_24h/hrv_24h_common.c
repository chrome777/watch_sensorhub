#include "falcon_config.h"
#include "board_config.h"
#if defined(USE_HRV_ALGO) && defined(USE_CONFIG_24H_MONITOR)
#include "hrv_24h.h"
#include "hrv_24h_common.h"

static uint8_t hrv_change_flag;

void set_hrv_change_flag(uint8_t flag)
{
    hrv_change_flag = flag;
}

uint8_t get_hrv_change_flag(void)
{
    return hrv_change_flag;
}

static void update_hrv_max_min_per_hour(uint32_t hrv_val, uint32_t timestamp)
{
    /*hour ui */
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(timestamp), &rtc_curr);

    int current_hour = rtc_curr.tm_hour;

    if (oneday_hrv_data.hrv_24_val[current_hour].hour_min == 0) {
        oneday_hrv_data.hrv_24_val[current_hour].hour_min = hrv_val;
    }

    if (hrv_val != 0 && hrv_val < oneday_hrv_data.hrv_24_val[current_hour].hour_min) {
        oneday_hrv_data.hrv_24_val[current_hour].hour_min = hrv_val;
    }
    else if (hrv_val > oneday_hrv_data.hrv_24_val[current_hour].hour_max) {
        oneday_hrv_data.hrv_24_val[current_hour].hour_max = hrv_val;
    }
}

static void update_hrv_today_max_min_value(uint32_t hrv_val)
{
    if (0 == hrv_val) {
        return;
    }

    if (hrv_val > oneday_hrv_data.today_hrv_up_lower_val.max) {
        oneday_hrv_data.today_hrv_up_lower_val.max = hrv_val;
    }

    if (0 == oneday_hrv_data.today_hrv_up_lower_val.min) {
        oneday_hrv_data.today_hrv_up_lower_val.min = hrv_val;
    }
    else if (hrv_val < oneday_hrv_data.today_hrv_up_lower_val.min) {
        oneday_hrv_data.today_hrv_up_lower_val.min = hrv_val;
    }
}

void falcon_process_hrv_data(uint32_t timestamp, uint32_t value)
{
    if (hrv_today_value_init_flag == 0) {
        hrv_today_value_init();
        hrv_today_value_init_flag = 1;
    }

    oneday_hrv_data.hrv_val = value;
    oneday_hrv_data.hrv_now_timestamp = timestamp;

    update_hrv_max_min_per_hour(value, timestamp);
    update_hrv_today_max_min_value(value);
    set_hrv_change_flag(1);
}

#endif
