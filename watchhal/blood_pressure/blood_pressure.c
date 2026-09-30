#include "heart.h"
#include "blood_pressure.h"
#include "blood_pressure_common.h"

#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)

oneday_bp_data_t oneday_bp_data;
uint8_t bp_today_value_init_flag;

static uint16_t sbp_val;
static uint16_t dbp_val;
static uint8_t g_blood_pressure_val_callback_times;

void bp_today_value_init(void)
{
}

void *get_bp_oneday_data(void)
{
    return (void *)&oneday_bp_data;
}

uint32_t get_bp_oneday_data_size(void)
{
    return sizeof(oneday_bp_data);
}

void reset_blood_pressure_today_data(void)
{
    bp_today_value_init_flag = 0;

    memset(&oneday_bp_data.blood_pressure_today_up_lower_val, 0, sizeof(oneday_bp_data.blood_pressure_today_up_lower_val));
    memmove(oneday_bp_data.bp_data_details, &oneday_bp_data.bp_data_details[(CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY], sizeof(bp_data_details_per_hour) * (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY);
    memset(&oneday_bp_data.bp_data_details[(CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY], 0, sizeof(bp_data_details_per_hour) * HOUR_DATA_IN_ONE_DAY);
    memset(oneday_bp_data.blood_pressure_24_val, 0, sizeof(oneday_bp_data.blood_pressure_24_val));
    oneday_bp_data.bp_avg_cnt = 0;
    oneday_bp_data.sbp_avg = 0.0f;
    oneday_bp_data.dbp_avg = 0.0f;
    oneday_bp_data.last_timestamp = 0;
    oneday_bp_data.last_sbp = 0;
    oneday_bp_data.last_dbp = 0;
}

static bool blood_pressure_is_valid(uint16_t sbp_val, uint16_t dbp_val)
{
    if (sbp_val >= BP_ERROR_HIGH_VALUE || sbp_val <= BP_ERROR_LOW_VALUE ||
        dbp_val >= BP_ERROR_HIGH_VALUE || dbp_val <= BP_ERROR_LOW_VALUE) {
        return false;
    }

    return true;
}

int check_blood_pressure_sensor_point(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count)
{
    uint16_t sbp_val, dbp_val;
    size_t index = 0;
    enum sensor_axis_type_t axis_type = SensorAxisInvalid;

    if (AsrPpgBp != sensor_type && AsrBgPpgBp != sensor_type) {
        return -1;
    }

    for (index = 0; index < count; index++) {
        axis_type = points[index].axis;
        if (TripleAxisSensorEvent != axis_type) {
            return -1;
        }
        else {
            dbp_val = points[index].x;
            sbp_val = points[index].y;
            if (blood_pressure_is_valid(sbp_val, dbp_val) == false) {
                return -1;
            }
        }
    }

    return 0;
}

void reset_blood_pressure_val_callback_times_and_value(void)
{
    sbp_val = 0;
    dbp_val = 0;
    g_blood_pressure_val_callback_times = 0;
    return;
}

static void update_bp_pre_hour_in_one_day(void)
{
    for (uint32_t i = 0; i < 24; i++) {
        uint32_t tmp_index = (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY + i;
        uint32_t sbpmax = 0, sbpmin = 0, dbpmax = 0, dbpmin = 0;

        for (uint32_t j = 0; j < BP_DETAILS_CNT_PER_HOUR; j++) {
            if (oneday_bp_data.bp_data_details[tmp_index].details_value[j].sbp_max == 0 || \
                oneday_bp_data.bp_data_details[tmp_index].details_value[j].sbp_min == 0 || \
                oneday_bp_data.bp_data_details[tmp_index].details_value[j].dbp_max == 0 || \
                oneday_bp_data.bp_data_details[tmp_index].details_value[j].dbp_min == 0) {
                continue;
            }

            update_max_min(oneday_bp_data.bp_data_details[tmp_index].details_value[j].sbp_max, oneday_bp_data.bp_data_details[tmp_index].details_value[j].sbp_min, &sbpmax, &sbpmin);
            oneday_bp_data.blood_pressure_24_val[i].sbp_max = (uint16_t)sbpmax;
            oneday_bp_data.blood_pressure_24_val[i].sbp_min = (uint16_t)sbpmin;

            update_max_min(oneday_bp_data.bp_data_details[tmp_index].details_value[j].dbp_max, oneday_bp_data.bp_data_details[tmp_index].details_value[j].dbp_min, &dbpmax, &dbpmin);
            oneday_bp_data.blood_pressure_24_val[i].dbp_max = (uint16_t)dbpmax;
            oneday_bp_data.blood_pressure_24_val[i].dbp_min = (uint16_t)dbpmin;
        }
    }
}

void wt_update_blood_pressure_val(SensorType sensor_type,
                                  struct sensor_dat_point_t *points,
                                  size_t count)
{
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    int ret = check_blood_pressure_sensor_point(sensor_type, points, count);
    if (ret != 0) {
        return;
    }

    for (int i = 0; i < count; i++) {
        int axis_type = (int)points[i].axis;
        uint16_t dbp_tmp = (uint16_t)(points[i].x);
        uint16_t sbp_tmp = (uint16_t)(points[i].y);
        switch (axis_type) {
            case SingleAxisSensorEvent:
                break;
            case SingleAxisIntSensorEvent:
                break;
            case TripleAxisSensorEvent:
                if (g_blood_pressure_val_callback_times <= BP_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    uint8_t bp_unpass = 0;
                    //if the value always abnormal, retry 7 times
                    if (sbp_tmp <= SBP_WARNING_LOW_VAL) {
                        if (sbp_tmp > sbp_val) {
                            sbp_val = sbp_tmp;
                        }
                        bp_unpass = 1;
                    }
                    else if (sbp_tmp >= SBP_WARNING_HIGH_VAL) {
                        if (sbp_tmp < sbp_val) {
                            sbp_val = sbp_tmp;
                        }
                        bp_unpass = 1;
                    }
                    if (dbp_tmp <= DBP_WARNING_LOW_VAL) {
                        if (dbp_tmp > dbp_val) {
                            dbp_val = dbp_tmp;
                        }
                        bp_unpass = 1;
                    }
                    else if (dbp_tmp >= DBP_WARNING_HIGH_VAL) {
                        if (dbp_tmp < dbp_val) {
                            dbp_val = dbp_tmp;
                        }
                        bp_unpass = 1;
                    }

                    if (bp_unpass) {
                        g_blood_pressure_val_callback_times++;
                        break;
                    }
                }

                //unlike blood oxygen, the original value is used here
                if (g_blood_pressure_val_callback_times <= BP_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    sbp_val = sbp_tmp;
                    dbp_val = dbp_tmp;
                }

#if 0//USE_LV_WATCH_BLOOD_PRESSURE_DATA_MANAGER != 0
                if (blood_pressure_is_valid(sbp_val, dbp_val) == true) {
                    uint32_t bp_u32 = dbp_val << 16 | sbp_val;
                    falcon_sensorhub_file_handle_event(FALCON_SENSORHUB_DATA_WRITE, bp_u32, second, sensor_type);
                }
#endif
                if (sensor_type == AsrPpgBp /*&& blood_pressure_handle != NULL*/  && blood_pressure_is_valid(sbp_val, dbp_val) == true) {
                    falcon_process_bp_data((uint32_t)points[i].timestamp, sbp_val, dbp_val);
                    save_data_to_rb((int16_t)sensor_type, &points[i], 1);
#if 0
                    blood_pressure_update_ui(sbp_val, dbp_val);
#endif
                }

            case CompressedTripleAxisSensorEvent:
                break;
            default:
                break;
        }
    }

    return;
}

void falcon_save_24h_blood_pressure_data(SensorType sensor_type, struct sensor_dat_point_t *points, size_t count)
{
    (void)sensor_type;
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    for (size_t i = 0; i < count; i++) {
        int axis_type = points[i].axis;
        if (axis_type == TripleAxisSensorEvent) {
            uint16_t dbp_tmp = (uint16_t)(points[i].x);
            uint16_t sbp_tmp = (uint16_t)(points[i].y);
            if (g_blood_pressure_val_callback_times <= BP_VAL_CALLBACK_TIME_RETRY_TIMES) {
                if (sbp_val == 0) {
                    sbp_val = sbp_tmp;
                }

                if (dbp_val == 0 && dbp_tmp < sbp_val) {
                    dbp_val = dbp_tmp;
                }

                if (sbp_tmp > SBP_WARNING_LOW_VAL && sbp_tmp < SBP_WARNING_HIGH_VAL &&
                    dbp_tmp > DBP_WARNING_LOW_VAL && dbp_tmp < DBP_WARNING_HIGH_VAL && sbp_tmp > dbp_tmp) {
                    sbp_val = sbp_tmp;
                    dbp_val = dbp_tmp;
                }

                if (sbp_tmp <= SBP_WARNING_LOW_VAL && (sbp_tmp > sbp_val)) {
                    sbp_val = sbp_tmp;
                }
                else if (sbp_tmp >= SBP_WARNING_HIGH_VAL && (sbp_tmp < sbp_val)) {
                    sbp_val = sbp_tmp;
                }

                if ((sbp_tmp > SBP_WARNING_LOW_VAL && sbp_tmp < SBP_WARNING_HIGH_VAL) &&
                    (sbp_val <= SBP_WARNING_LOW_VAL || sbp_val >= SBP_WARNING_HIGH_VAL || sbp_val < sbp_tmp)) {
                    /*sbp_tmp is normal value but sbp_val is not */
                    sbp_val = sbp_tmp;
                }

                if (dbp_tmp <= DBP_WARNING_LOW_VAL && dbp_tmp > dbp_val && dbp_tmp < sbp_val) {
                    dbp_val = dbp_tmp;
                }
                else if (dbp_tmp >= DBP_WARNING_HIGH_VAL && dbp_tmp < dbp_val && dbp_tmp < sbp_val) {
                    dbp_val = dbp_tmp;
                }

                if ((dbp_tmp > DBP_WARNING_LOW_VAL && dbp_tmp < DBP_WARNING_HIGH_VAL) &&
                    (dbp_val <= DBP_WARNING_LOW_VAL || dbp_val >= DBP_WARNING_HIGH_VAL) && dbp_tmp < sbp_val) {
                    /*dbp_tmp is normal value but dbp_val is not */
                    dbp_val = dbp_tmp;
                }

                uint8_t bp_val_match = 0;
                if (sbp_val > SBP_WARNING_LOW_VAL && sbp_val < SBP_WARNING_HIGH_VAL &&
                    dbp_val > DBP_WARNING_LOW_VAL && dbp_val < DBP_WARNING_HIGH_VAL && sbp_val > dbp_val) {
                    bp_val_match = 1;
                }

                if (!bp_val_match && g_blood_pressure_val_callback_times < BP_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    g_blood_pressure_val_callback_times++;
                    printf("bp_changed callback_times = %d, sbp_val = %d, dbp_val = %d\n",
                           g_blood_pressure_val_callback_times, sbp_val, dbp_val);
                    break;
                }
            }

            printf("falcon_sensorhub_data_write_handle_event sbp_val = %d, dbp_val = %d\n", sbp_val, dbp_val);
#if USE_LV_WATCH_BLOOD_PRESSURE_DATA_MANAGER != 0
            if ((get_24h_ever_save_data_flag() == false) && (blood_pressure_is_valid(sbp_val, dbp_val) == true)) {
                falcon_process_bp_data((uint32_t)points[i].timestamp, sbp_val, dbp_val);
                points[i].x = dbp_val;
                points[i].y = sbp_val;

                save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                release_blood_pressure_sensorhub_24h_cb((void *)&Blood_Pressure_24H_Type);
                set_24h_ever_save_data_flag(true);
            }
#endif
        }
    }

    return;
}

#endif
