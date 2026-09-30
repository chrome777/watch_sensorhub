#include "heart.h"
#include "blood_glucose.h"
#include "blood_glucose_common.h"

#if defined(USE_BG_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_GLUCOSE)

oneday_bg_data_t oneday_bg_data;
uint8_t bg_today_value_init_flag;

static float bg_val;
static uint8_t g_blood_glucose_val_callback_times;

static bg_modeling_info_t g_bg_modeling_info = {0};
#define MEASURE_REPEATS_TIME    3
static int repeat_times = 0;

void reset_repeat_time(void)
{
    repeat_times = 0;
    bg_val = 0.0f;
}

void bg_today_value_init(void)
{
}

void *get_bg_oneday_data(void)
{
    return (void *)&oneday_bg_data;
}

uint32_t get_bg_oneday_data_size(void)
{
    return sizeof(oneday_bg_data);
}

void reset_blood_glucose_today_data(void)
{
    memset(&oneday_bg_data, 0, sizeof(oneday_bg_data));
}

bg_modeling_info_t *get_bg_modeling_info(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s:%u:%u, %f, %f", __func__,
        g_bg_modeling_info.last_dining_hour, g_bg_modeling_info.last_dining_minute, g_bg_modeling_info.real_value, g_bg_modeling_info.measured_value);
    return &g_bg_modeling_info;
}

void set_bg_modeling_info(bg_modeling_info_t *info)
{
    if (NULL != info) {
        memcpy(&g_bg_modeling_info, info, sizeof(bg_modeling_info_t));
    }
}

void reset_bg_modeling_info(void)
{
    memset(&g_bg_modeling_info, 0, sizeof(bg_modeling_info_t));
}

static bool blood_glucose_is_valid(float bg_val)
{
    if (bg_val >= BG_ERROR_HIGH_VALUE || bg_val <= BG_ERROR_LOW_VALUE) {
        return false;
    }

    return true;
}

void reset_blood_glucose_val_callback_times_and_value(void)
{
    bg_val = 0;
    g_blood_glucose_val_callback_times = 0;
    return;
}

static void update_bg_max_min_per_hour(float bg_val, uint32_t second)
{
    /*hour ui */
    sensor_rtc_time rtc_curr = { 0 };

    seconds_to_time(convert_utc_to_local_sec_timestamps(second), &rtc_curr);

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

void falcon_save_24h_blood_glucose_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count)
{
    (void)sensor_type;
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    for (size_t i = 0; i < count; i++) {
        int axis_type = points[i].axis;
        if (axis_type == TripleAxisSensorEvent) {
            float bg_tmp = (float)(points[i].x);
            if (g_blood_glucose_val_callback_times <= BG_VAL_CALLBACK_TIME_RETRY_TIMES) {
                if (bg_val == 0) {
                    bg_val = bg_tmp;
                }

                if (bg_tmp > BG_WARNING_LOW_VAL && bg_tmp < BG_WARNING_HIGH_VAL) {
                    bg_val = bg_tmp;
                }

                if (bg_tmp <= BG_WARNING_LOW_VAL && (bg_tmp > bg_val)) {
                    bg_val = bg_tmp;
                }
                else if (bg_tmp >= BG_WARNING_HIGH_VAL && (bg_tmp < bg_val)) {
                    bg_val = bg_tmp;
                }

                if ((bg_tmp > BG_WARNING_LOW_VAL && bg_tmp < BG_WARNING_HIGH_VAL) &&
                    (bg_val <= BG_WARNING_LOW_VAL || bg_val >= BG_WARNING_HIGH_VAL || bg_val < bg_tmp)) {
                    /*bg_tmp is normal value but bg_val is not */
                    bg_val = bg_tmp;
                }

                uint8_t bg_val_match = 0;
                if (bg_val > BG_WARNING_LOW_VAL && bg_val < BG_WARNING_HIGH_VAL) {
                    bg_val_match = 1;
                }

                if (!bg_val_match && g_blood_glucose_val_callback_times < BG_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    g_blood_glucose_val_callback_times++;
                    printf("bg_changed callback_times = %d, bg_val = %f\n", g_blood_glucose_val_callback_times, bg_val);
                    break;
                }
            }

            printf("falcon_sensorhub_data_write_handle_event bg_val = %f\n", bg_val);
#if USE_LV_WATCH_BLOOD_GLUCOSE_DATA_MANAGER != 0
            if ((get_24h_ever_save_data_flag() == false) && (blood_glucose_is_valid(bg_val) == true)) {
                falcon_process_bg_data((uint32_t)points[i].timestamp, bg_val);
                points[i].x = bg_val;
                save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                release_blood_glucose_sensorhub_24h_cb((void *)&Blood_Glucose_24H_Type);

                set_24h_ever_save_data_flag(true);
            }
#endif
        }
    }

    return;
}

static sensor_rtc_time utc_to_rtc(uint32_t timestamps)
{
    uint32_t clock_ = convert_utc_to_local_sec_timestamps(timestamps);
    sensor_rtc_time clk = { 0 };

    TIMESTAMP_2_DATETIME(clock_, &clk);
    return clk;
}

void wt_update_blood_glucose_val(SensorType sensor_type,
                          struct sensor_dat_point_t *points,
                          size_t count)
{
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    float correct_param = 1.0f;
    bg_modeling_info_t *info = get_bg_modeling_info();
    uint32_t current_timestamp = pmic_rtc_get_utc_sec();
    if (info->timestamp != 0 && current_timestamp - info->timestamp >= 24 * 3600) {
        reset_bg_modeling_info();
    }

    for (int i = 0; i < count; i++) {
        int axis_type = (int)points[i].axis;
        float bg_tmp = (float)(points[i].x);
        switch (axis_type) {
            case SingleAxisSensorEvent:
                break;
            case SingleAxisIntSensorEvent:
                break;
            case TripleAxisSensorEvent:
                if (g_blood_glucose_val_callback_times <= BG_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    uint8_t bg_unpass = 0;
                    //if the value always abnormal, retry 7 times
                    if (bg_tmp <= BG_WARNING_LOW_VAL) {
                        if (bg_tmp > bg_val) {
                            bg_val = bg_tmp;
                        }
                        bg_unpass = 1;
                    }
                    else if (bg_tmp >= BG_WARNING_HIGH_VAL) {
                        if (bg_tmp < bg_val) {
                            bg_val = bg_tmp;
                        }
                        bg_unpass = 1;
                    }

                    if (bg_unpass) {
                        g_blood_glucose_val_callback_times++;
                        break;
                    }
                }
                // over 7 times
                else {
                    break;
                }

                //unlike blood oxygen, the original value is used here
                bg_val = bg_tmp;
                repeat_times++;
                if (repeat_times < MEASURE_REPEATS_TIME) {
                    bg_val += bg_tmp / MEASURE_REPEATS_TIME;
                    break;
                }
#if USE_LV_WATCH_BLOOD_GLUCOSE_DATA_MANAGER != 0
                if (sensor_type == AsrPpgBg && blood_glucose_is_valid(bg_val) == true) {
                    if (info->real_value != 0) {
                        sensor_rtc_time tm_info = utc_to_rtc(current_timestamp);
                        int cur_time = tm_info.tm_hour * 60 + tm_info.tm_min;
                        int measure_time = info->last_dining_hour * 60 + info->last_dining_minute;
                        int delta_min = cur_time >= measure_time ? cur_time - measure_time : cur_time + 24 - measure_time;
                        // 离用餐时间越远，校准的权重越小
                        if (delta_min >= 8 * 60) {
                            correct_param = 0.3 * info->real_value / info->measured_value + (1 - 0.3);
                        }
                        else if (delta_min >= 3 * 60) {
                            correct_param = 0.6 * info->real_value / info->measured_value + (1 - 0.6);
                        }
                        else if (delta_min >= 1 * 60) {
                            correct_param = 0.8 * info->real_value / info->measured_value + (1 - 0.8);
                        }
                        else if (delta_min >= 0) {
                            correct_param = info->real_value / info->measured_value;
                        }
                    }
                    oneday_bg_data.bg_val = correct_param * bg_val;
                    falcon_process_bg_data((uint32_t)points[i].timestamp, bg_val);
                    save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                }
#endif
            case CompressedTripleAxisSensorEvent:
                break;
            default:
                break;
        }
    }

    if (repeat_times == MEASURE_REPEATS_TIME) {
        bg_val = 0.0f;
        repeat_times = 0;
    }

    return;
}

#endif
