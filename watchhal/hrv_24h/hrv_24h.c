#include "heart.h"
#include "hrv_24h.h"
#include "hrv_24h_common.h"

#if defined(USE_HRV_ALGO) && defined(USE_CONFIG_24H_MONITOR)

oneday_hrv_data_t oneday_hrv_data;
uint8_t hrv_today_value_init_flag;

static float hrv_val;
static uint8_t g_hrv_val_callback_times;

void hrv_today_value_init(void)
{
}

void *get_hrv_oneday_data(void)
{
    return (void *)&oneday_hrv_data;
}

uint32_t get_hrv_oneday_data_size(void)
{
    return sizeof(oneday_hrv_data);
}

void reset_hrv_today_data(void)
{
    memset(&oneday_hrv_data, 0, sizeof(oneday_hrv_data));
}

void reset_hrv_val_callback_times_and_value(void)
{
    hrv_val = 0;
    g_hrv_val_callback_times = 0;
}

void falcon_save_24h_hrv_data(SensorType sensor_type,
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
            hrv_val = points[i].x;
            if (hrv_val != 0) {
                g_hrv_val_callback_times++;
                if (g_hrv_val_callback_times >= HRV_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    g_hrv_val_callback_times = 0;
                    if (get_24h_ever_save_data_flag() == false) {
                        falcon_process_hrv_data((uint32_t)points[i].timestamp, (uint32_t)hrv_val);
                        save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                        release_hrv_sensorhub_24h_cb((void *)&Hrv_24H_Type);
                        set_24h_ever_save_data_flag(true);
                    }
                }
            }
        }
    }
}

#endif
