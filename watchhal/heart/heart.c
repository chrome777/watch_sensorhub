#include "heart.h"

#if defined(USE_HR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

oneday_hr_data_t oneday_hr_data;

static uint8_t heartRateVal;
static uint8_t tempRateVal;

void *get_hr_oneday_data(void)
{
    return (void *)&oneday_hr_data;
}

uint32_t get_hr_oneday_data_size(void)
{
    return sizeof(oneday_hr_data);
}

void reset_heart_rate_today_data(void)
{
    oneday_hr_data.today_min = 0;
    oneday_hr_data.today_max = 0;
    oneday_hr_data.hr_avg = 0;
    oneday_hr_data.hr_avg_cnt = 0;
    oneday_hr_data.d_rest = 0;
    oneday_hr_data.d_warmup = 0;
    oneday_hr_data.d_fatburn = 0;
    oneday_hr_data.d_aerobic = 0;
    oneday_hr_data.d_anaerobic = 0;
    oneday_hr_data.d_maximum = 0;

    memmove(oneday_hr_data.detailsValue, &oneday_hr_data.detailsValue[HOUR_DATA_IN_ONE_DAY], sizeof(data_details_per_hour) * (CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY);
    memset(&oneday_hr_data.detailsValue[(CACHE_DATA_IN_DAYS - 1) * HOUR_DATA_IN_ONE_DAY], 0, sizeof(data_details_per_hour) * HOUR_DATA_IN_ONE_DAY);
    memset(oneday_hr_data.bestValue, 0, sizeof(oneday_hr_data.bestValue));
}

void falcon_save_24h_heart_rate_data(SensorType sensor_type,
                                     struct sensor_dat_point_t *points,
                                     size_t count)
{
    if (!points) {
        printf("%s return for invalid data point.\n", __func__);
        return;
    }

    for (size_t i = 0; i < count; i++) {
        int axis_type = points[i].axis;

        if (axis_type == TripleAxisSensorEvent) {
#if USE_LV_WATCH_HEART_RATE_DATA_MANAGER
            tempRateVal = (uint8_t)(points[i].x);
            if (tempRateVal != 0 /* && tempRateVal != heartRateVal */) {
                if (sensor_type == AsrBgHR) {
                    heartRateVal = tempRateVal;
#if 0
                    falcon_sensorhub_data_write_handle_event(heartRateVal, second, AsrBgHR);
#else
                    /*only save one */
                    if (get_24h_ever_save_data_flag() == false) {
                        falcon_process_heart_rate_data((uint32_t)points[i].timestamp, heartRateVal);
                        save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                        release_heartrate_sensorhub_24h_cb((void *)&Heart_Rate_24H_Type);
                        set_24h_ever_save_data_flag(true);
                    }
#endif
                }
            }
#endif /*USE_LV_WATCH_HEART_RATE_DATA_MANAGER*/
        }
    }
}

#endif
