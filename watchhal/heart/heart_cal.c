#include "sensorhub_common_interface.h"
#include "heart.h"
#include "heart_cal.h"

#if defined(USE_HR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

static uint8_t hr_is_rest(uint8_t heartRateVal)
{
    body_info_t info;
    uint8_t age, dangerousRate;

    sensor_get_body_info(&info);
    age = info.age;
    dangerousRate = 220 - age;

    return (heartRateVal < dangerousRate / 2) ? 1 : 0;
}

void init_max_min(uint32_t ori_max, uint32_t ori_min, uint32_t *max, uint32_t *min)
{
    if (ori_max > *max) {
        *max = ori_max;
    }

    if (ori_min == 0) {
        *min = *max;
    }
    else {
        *min = ori_min;
    }
}

void update_max_min(uint32_t last_max, uint32_t last_min, uint32_t *max, uint32_t *min)
{
    if (*max < last_max) {
        *max = last_max;
    }

    if (*min == 0) {
        *min = last_min;
    }
    else if (*min > last_min) {
        *min = last_min;
    }
}

void cal_max_min(uint32_t val, uint32_t *max, uint32_t *min)
{
    if (*min == 0 || val < *min) {
        *min = val;
    }

    if (val > *max) {
        *max = val;
    }
}

void cal_oneday_zone(uint32_t second)
{
    uint32_t from_time = second - second % SEC_IN_ONE_DAY;
    uint32_t to_time = from_time + SEC_IN_ONE_DAY - 1;
    body_info_t info;

    sensor_get_body_info(&info);

    uint8_t dangerous_hr_val = 220 - info.age;

    if (oneday_hr_data.g_heartrate_pre_timestamp < from_time && oneday_hr_data.g_heartrate_now_timestamp >= from_time) {
        //cross zero, reset zone.
        oneday_hr_data.g_heartrate_pre_timestamp = second;
        oneday_hr_data.g_heartrate_now_timestamp = second;
        oneday_hr_data.d_rest = 0;
        oneday_hr_data.d_warmup = 0;
        oneday_hr_data.d_fatburn = 0;
        oneday_hr_data.d_aerobic = 0;
        oneday_hr_data.d_anaerobic = 0;
        oneday_hr_data.d_maximum = 0;
    }

    if (oneday_hr_data.g_heartrate_now_timestamp > oneday_hr_data.g_heartrate_pre_timestamp && oneday_hr_data.g_heartrate_now_timestamp >= from_time && oneday_hr_data.g_heartrate_now_timestamp <= to_time && oneday_hr_data.g_heartrate_pre_timestamp >= from_time && oneday_hr_data.g_heartrate_pre_timestamp <= to_time) {
        uint32_t diff_timestamp = oneday_hr_data.g_heartrate_now_timestamp - oneday_hr_data.g_heartrate_pre_timestamp;

        if (oneday_hr_data.now_heartRateVal > 0 && oneday_hr_data.now_heartRateVal < 0.5 * dangerous_hr_val) {
            oneday_hr_data.d_rest += diff_timestamp;
        }
        else if (oneday_hr_data.now_heartRateVal >= 0.5 * dangerous_hr_val && oneday_hr_data.now_heartRateVal < 0.6 * dangerous_hr_val) {
            oneday_hr_data.d_warmup += diff_timestamp;
        }
        else if (oneday_hr_data.now_heartRateVal >= 0.6 * dangerous_hr_val && oneday_hr_data.now_heartRateVal < 0.7 * dangerous_hr_val) {
            oneday_hr_data.d_fatburn += diff_timestamp;
        }
        else if (oneday_hr_data.now_heartRateVal >= 0.7 * dangerous_hr_val && oneday_hr_data.now_heartRateVal < 0.8 * dangerous_hr_val) {
            oneday_hr_data.d_aerobic += diff_timestamp;
        }
        else if (oneday_hr_data.now_heartRateVal >= 0.8 * dangerous_hr_val && oneday_hr_data.now_heartRateVal < 0.9 * dangerous_hr_val) {
            oneday_hr_data.d_anaerobic += diff_timestamp;
        }
        else if (oneday_hr_data.now_heartRateVal >= 0.9 * dangerous_hr_val) {
            oneday_hr_data.d_maximum += diff_timestamp;
        }
    }
}

void cal_oneday_reset_average(uint8_t heartRateVal)
{
    if (hr_is_rest(heartRateVal)) {
        oneday_hr_data.hr_avg = running_avg_update(oneday_hr_data.hr_avg_cnt, oneday_hr_data.hr_avg, (float)heartRateVal);
        oneday_hr_data.hr_avg_cnt++;
    }
}

void cal_heart_rate_details_per_hour(uint32_t val, data_details_per_hour *details_value, sensor_rtc_time rtc_curr)
{
    int current_hour = rtc_curr.tm_hour;
    int current_min = rtc_curr.tm_min;
    int index = current_min / HR_DETAILS_PERIOD;

    cal_max_min(val, &details_value[current_hour].details_value[index].hour_max, &details_value[current_hour].details_value[index].hour_min);
}

#endif
