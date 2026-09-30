#include "heart.h"
#include "heart_cal.h"
#include "heart_common.h"

#if defined(USE_HR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

static uint8_t hr_change_flag;

void set_hr_change_flag(uint8_t flag)
{
    hr_change_flag = flag;
}

uint8_t get_hr_change_flag(void)
{
    return hr_change_flag;
}

static void heart_rate_save_now_and_pre_related(uint8_t heartRateVal, uint32_t second)
{
    second = convert_utc_to_local_sec_timestamps(second);
    oneday_hr_data.now_heartRateVal = heartRateVal;

    if (oneday_hr_data.g_heartrate_pre_timestamp == 0) {
        oneday_hr_data.g_heartrate_pre_timestamp = oneday_hr_data.g_heartrate_now_timestamp = second;
    }
    else {
        oneday_hr_data.g_heartrate_pre_timestamp = oneday_hr_data.g_heartrate_now_timestamp;
        oneday_hr_data.g_heartrate_now_timestamp = second;
    }

    cal_oneday_zone(second);
    cal_oneday_reset_average(heartRateVal);
}

static void update_heart_rate_details_per_hour(uint8_t val, uint32_t timestamp)
{
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(timestamp), &rtc_curr);

    int current_hour = rtc_curr.tm_hour;
    int current_min = rtc_curr.tm_min;
    int index = current_min / HR_DETAILS_PERIOD;

    cal_max_min(val, &oneday_hr_data.detailsValue[(CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY + current_hour].details_value[index].hour_max, &oneday_hr_data.detailsValue[(CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY + current_hour].details_value[index].hour_min);
}

static void heart_update_today_max_min_value(uint8_t heartRateVal)
{
    if (0 == heartRateVal) {
        return;
    }

    oneday_hr_data.today_max = (heartRateVal > oneday_hr_data.today_max) ? heartRateVal : oneday_hr_data.today_max;

    if (0 == oneday_hr_data.today_min) {
        oneday_hr_data.today_min = heartRateVal;
    }
    else {
        oneday_hr_data.today_min = (heartRateVal < oneday_hr_data.today_min) ? heartRateVal : oneday_hr_data.today_min;
    }
}

void falcon_process_heart_rate_data(uint32_t timestamp, uint8_t value)
{
    sample_mode_t sample_mode = get_heart_rate_sample_mode();

    heart_rate_save_now_and_pre_related(value, timestamp);

    if (sample_mode == SAMPLE_DETAIL) {
        update_heart_rate_details_per_hour(value, timestamp);
    }

    heart_update_today_max_min_value(value);
    set_hr_change_flag(1);
}

#endif
