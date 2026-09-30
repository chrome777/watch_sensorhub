#include "sensorhub_pressure.h"
#include "sensorhub_pressure_common.h"

#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))

oneday_stress_data_t oneday_stress_data;
char pressure_today_value_init_flag;

void pressure_today_value_init(void)
{
}

void *get_stress_oneday_data(void)
{
    return (void *)&oneday_stress_data;
}

uint32_t get_stress_oneday_data_size(void)
{
    return sizeof(oneday_stress_data);
}

void reset_pressure_oneday_data(void)
{
    reset_pressure_today_data();
}

void falcon_save_pressure_data(unsigned stress, bool in_24h)
{
    struct sensor_dat_point_t points;
    uint32_t utc_sec = pmic_rtc_get_utc_sec();
    uint8_t cached_value = get_pressure_callback_value();

    add_pressure_callback_times(1);
    uint8_t callback_times = get_pressure_callback_times();

    if (stress > 100) {
        stress = 100;
    }
    if (cached_value == 0) {
        set_pressure_callback_value(stress);
    }
    else if (stress < cached_value) {
        set_pressure_callback_value(stress);
    }
    uint8_t callback_value = get_pressure_callback_value();
    SensorType sensor_type = AsrBgPpgPressure;

    if (in_24h) {
        sensor_type = AsrBgPpgPressure;    //for 24h pressure.
    }
    else {
        sensor_type = AsrPpgPressure;         //for breath app.
    }

    printf("%s utc_sec:%lu stress:%d cached_value:%d callback_value:%d callback_times:%d sensor_type:%d\n", __func__, utc_sec, stress, cached_value, callback_value, callback_times, sensor_type);

    if (callback_value != 0) {
        falcon_process_pressure_data(utc_sec, callback_value);
        points.timestamp = (uint64_t)utc_sec;
        points.axis = TripleAxisSensorEvent;
        points.x = (float)stress;
        save_data_to_rb((int16_t)sensor_type, &points, 1);
        release_pressure_sensorhub_24h_cb((void *)&Pressure_24H_Type);
    }
    return;
}

#endif
