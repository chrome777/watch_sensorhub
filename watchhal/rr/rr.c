#include "heart.h"
#include "rr.h"
#include "rr_common.h"

#if defined(USE_RR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

oneday_rr_data_t oneday_rr_data;
uint8_t rr_today_value_init_flag;

static float rr_val;
static uint8_t g_rr_val_callback_times;

void rr_today_value_init(void)
{
}

void *get_rr_oneday_data(void)
{
    return (void *)&oneday_rr_data;
}

uint32_t get_rr_oneday_data_size(void)
{
    return sizeof(oneday_rr_data);
}

void reset_rr_today_data(void)
{
    memset(&oneday_rr_data, 0, sizeof(oneday_rr_data));
}

void reset_rr_val_callback_times_and_value(void)
{
    rr_val = 0;
    g_rr_val_callback_times = 0;
}

void falcon_save_24h_rr_data(SensorType sensor_type,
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
            rr_val = points[i].x;
            if (rr_val != 0) {
                g_rr_val_callback_times++;
                if (g_rr_val_callback_times >= RR_VAL_CALLBACK_TIME_RETRY_TIMES) {
                    g_rr_val_callback_times = 0;
                    if (get_24h_ever_save_data_flag() == false) {
                        falcon_process_rr_data((uint32_t)points[i].timestamp, (uint32_t)rr_val);
                        save_data_to_rb((int16_t)sensor_type, &points[i], 1);
                        release_rr_sensorhub_24h_cb((void *)&Rr_24H_Type);
                        set_24h_ever_save_data_flag(true);
                    }
                }
            }
        }
    }
}

#endif
