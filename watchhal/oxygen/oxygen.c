#include "heart.h"
#include "oxygen.h"
#include "oxygen_common.h"

#if defined (USE_SPO2_ALGO) && defined (USE_CONFIG_24H_MONITOR)

oneday_spo2_data_t oneday_spo2_data;
uint8_t oxygen_today_value_init_flag;

static uint8_t g_oxygen_val_callback_times;

void spo2_today_value_init(void)
{
}

void *get_spo2_oneday_data(void)
{
    return (void *)&oneday_spo2_data;
}

uint32_t get_spo2_oneday_data_size(void)
{
    return sizeof(oneday_spo2_data);
}

void reset_oxygen_today_data(void)
{
    oxygen_today_value_init_flag = 0;

    memset(&oneday_spo2_data.today_up_lower_val, 0, sizeof(oneday_spo2_data.today_up_lower_val));
    memmove(oneday_spo2_data.spo2_data_details, &oneday_spo2_data.spo2_data_details[HOUR_DATA_IN_ONE_DAY], sizeof(spo2_data_details_per_hour) * (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY);
    memset(&oneday_spo2_data.spo2_data_details[(CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY], 0, sizeof(spo2_data_details_per_hour) * HOUR_DATA_IN_ONE_DAY);
    memset(oneday_spo2_data.oxygen_24_val, 0, sizeof(oneday_spo2_data.oxygen_24_val));
}
#if 0
static void update_spo2_pre_hour_in_one_day(void)
{
    for (uint32_t i = 0; i < 24; i++) {
        uint32_t tmp_index = (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY + i;
        uint32_t max = 0, min = 0;

        for (uint32_t j = 0; j < SPO2_DETAILS_CNT_PER_HOUR; j++) {
            if (oneday_spo2_data.spo2_data_details[tmp_index].details_value[j].max == 0 || \
                oneday_spo2_data.spo2_data_details[tmp_index].details_value[j].min == 0) {
                continue;
            }

            update_max_min(oneday_spo2_data.spo2_data_details[tmp_index].details_value[j].max, oneday_spo2_data.spo2_data_details[tmp_index].details_value[j].min, &max, &min);
            oneday_spo2_data.oxygen_24_val[i].max = max;
            oneday_spo2_data.oxygen_24_val[i].min = min;
        }
    }
}
#endif
void reset_oxygen_val_callback_times_and_value(void)
{
//    oneday_spo2_data.oxygen_val = 0;
    g_oxygen_val_callback_times = 0;
    return;
}

void falcon_save_24h_oxygen_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count)
{
    (void)sensor_type;
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    for (size_t i = 0; i < count; i++) {
        int axis_type = points[i].axis;
        if (axis_type == TripleAxisSensorEvent) {
            uint8_t temp = (uint8_t)(points[i].x);
            if (temp == 0) {
                printf("%s no need save\n", __func__);
            }
#if 0
            else if ((temp <= SPO2_WARNING_VAL) && (g_oxygen_val_callback_times <= SPO2_VAL_CALLBACK_TIME_RETRY_TIMES)) {
                //if the value always abnormal, get the max oxygen value in retry 7 times
                if (temp > oneday_spo2_data.oxygen_val) {
                    oneday_spo2_data.oxygen_val = temp;
                }

                g_oxygen_val_callback_times++;
                break;
            }
#endif
            else {
#if USE_LV_WATCH_OXYGEN_DATA_MANAGER != 0
                if ((get_24h_ever_save_data_flag() == false) && (temp >= SPO2_ERROR_VAL)) {
                    falcon_process_oxygen_data((uint32_t)points[i].timestamp, temp);
                    save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                    release_oxygen_sensorhub_24h_cb((void *)&Oxygen_24H_Type);
                    set_24h_ever_save_data_flag(true);
                }
#endif
            }
        }
    }

    return;
}

oxygen_minitor_result check_oxygen_sensor_point(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count)
{
    oxygen_minitor_result ret = OXYGEN_MONITOR_SUCCESS;
    int32_t spo2_val, over_mems_flag;
    /*int32_t trust_level; */
    size_t index = 0;
    enum sensor_axis_type_t axis_type = SensorAxisInvalid;

    if (PpgSpo2 != sensor_type && AsrBgPpgSpo2 != sensor_type) {
        return OXYGEN_MONITOR_INVALID;
    }

    for (index = 0; index < count; index++) {
        axis_type = points[index].axis;
        if (TripleAxisSensorEvent != axis_type) {
            ret = OXYGEN_MONITOR_INVALID;
            break;
        }
        else {
            spo2_val = points[index].x;
            /*trust_level = points[index].y; */
            over_mems_flag = points[index].z;

            if (spo2_val == -1) {
                ret = OXYGEN_MONITOR_FAIL;/*OXYGEN_MONITOR_FAIL_X_NO_TOUCH; */
                break;
            }
            else if (spo2_val == -2) {
                ret = OXYGEN_MONITOR_FAIL;/*OXYGEN_MONITOR_FAIL_X_TIME_OUT; */
                break;
            }

            if (OXYGEN_OVER_MEMS_FLAG_INFLUENCE == over_mems_flag && spo2_val <= 93) {
                ret = OXYGEN_MONITOR_FAIL_INFLUENCE;
                break;
            }
            else if (OXYGEN_OVER_MEMS_FLAG_BIG_MOVE == over_mems_flag) {
                ret = OXYGEN_MONITOR_FAIL_BIG_MOVE;
                break;
            }
            else if (OXYGEN_OVER_MEMS_FLAG_SLIGHTLY == over_mems_flag) {
                ret = OXYGEN_MONITOR_KEEP_STILL;
            }
        }
    }

    return ret;
}

void wt_update_oxygen_val(SensorType sensor_type,
                          struct sensor_dat_point_t *points,
                          size_t count)
{
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    /*svc_print_sensor_data(sensor_type, points, count); */
    /*chylang add 220504 start; */
    /*Active test, only process valid data; when there is invalid data, close the sensor in oxygen_llob_charge_check_task_cb */
    oxygen_minitor_result ret = check_oxygen_sensor_point(sensor_type, points, count);

    if (OXYGEN_MONITOR_SUCCESS != ret && OXYGEN_MONITOR_KEEP_STILL != ret) {
        switch (ret) {
            case OXYGEN_MONITOR_FAIL:
            case OXYGEN_MONITOR_FAIL_BIG_MOVE:
                break;

            default:
                break;
        }

        return;
    }
    /*chylang add 220504 end; */

    for (size_t i = 0; i < count; i++) {
        int axis_type = (int)points[i].axis;
        uint8_t temp = (uint8_t)(points[i].x);

        switch (axis_type) {
            case SingleAxisSensorEvent:
                break;
            case SingleAxisIntSensorEvent:
                break;
            case TripleAxisSensorEvent:
                if (temp == 0) {
                    break;
                }
#if 0
                else if ((temp <= SPO2_WARNING_VAL) && (g_oxygen_val_callback_times <= SPO2_VAL_CALLBACK_TIME_RETRY_TIMES)) {
                    if (temp > oneday_spo2_data.oxygen_val) {
                        oneday_spo2_data.oxygen_val = temp;
                    }

                    g_oxygen_val_callback_times++;
                    break;
                }
#endif
                else {
#if USE_LV_WATCH_OXYGEN_DATA_MANAGER != 0
                    if (temp >= SPO2_ERROR_VAL && sensor_type == PpgSpo2 /* && oxygen_handle != NULL*/) {
                        falcon_process_oxygen_data((uint32_t)points[i].timestamp, temp);
                        save_data_to_rb((int16_t)sensor_type, &points[i], 1);
#if 0
                        oxygen_update_ui(oxygen_val);
#endif
                    }
#endif
                }
                break;
            case CompressedTripleAxisSensorEvent:
                break;
            default:
                break;
        }
    }

    return;
}

#endif
