#include "board_config.h"
#include "sensor_board_private.h"
#include "oxygen_common.h"
#include "oxygen.h"

#if defined (USE_SPO2_ALGO) && defined (USE_CONFIG_24H_MONITOR)

static uint8_t spo2_change_flag;

void set_spo2_change_flag(uint8_t flag)
{
    spo2_change_flag = flag;
}

uint8_t get_spo2_change_flag(void)
{
    return spo2_change_flag;
}

static void update_oxygen_max_min_per_hour(uint8_t val, uint32_t timestamp)
{
    /*hour ui */
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(timestamp), &rtc_curr);

    int current_hour = rtc_curr.tm_hour;
    int min_index = rtc_curr.tm_min / SPO2_DETAILS_PERIOD;
    int tmp_index = (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY + current_hour;

    if (oneday_spo2_data.spo2_data_details[tmp_index].details_value[min_index].min == 0) {
        oneday_spo2_data.spo2_data_details[tmp_index].details_value[min_index].min = val;
    }

    if ((val != 0) && (val < oneday_spo2_data.spo2_data_details[tmp_index].details_value[min_index].min)) {
        oneday_spo2_data.spo2_data_details[tmp_index].details_value[min_index].min = val;
    }
    else if (val > oneday_spo2_data.spo2_data_details[tmp_index].details_value[min_index].max) {
        oneday_spo2_data.spo2_data_details[tmp_index].details_value[min_index].max = val;
    }
}

static void update_oxygen_today_max_min_value(uint8_t val)
{
    if (0 == val) {
        return;
    }

    if (val > oneday_spo2_data.today_up_lower_val.max) {
        oneday_spo2_data.today_up_lower_val.max = val;
    }

    if (0 == oneday_spo2_data.today_up_lower_val.min) {
        oneday_spo2_data.today_up_lower_val.min = val;
    }
    else if (val < oneday_spo2_data.today_up_lower_val.min) {
        oneday_spo2_data.today_up_lower_val.min = val;
    }
}

void falcon_process_oxygen_data(uint32_t timestamp, uint8_t value)
{
    if (oxygen_today_value_init_flag == 0) {
        spo2_today_value_init();
        oxygen_today_value_init_flag = 1;
    }

    oneday_spo2_data.oxygen_val = value;
    oneday_spo2_data.oxygen_now_timestamp = timestamp;

    update_oxygen_max_min_per_hour(value, timestamp);
    update_oxygen_today_max_min_value(value);
    set_spo2_change_flag(1);
}

#endif
