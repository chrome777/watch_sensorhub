#include "sensorhub_pressure.h"
#include "sensorhub_pressure_common.h"

#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))

static uint8_t pressure_change_flag;
static uint8_t g_pressure_high_threshold = 75;
static uint8_t g_pressure_medium_threshold = 50;
static uint8_t g_pressure_low_threshold = 25;

void set_pressure_change_flag(uint8_t flag)
{
    pressure_change_flag = flag;
}

uint8_t get_pressure_change_flag(void)
{
    return pressure_change_flag;
}

uint8_t get_last_pressure_data_value(void)
{
    return oneday_stress_data.g_last_pressure_data_info.value;
}

uint32_t get_last_pressure_data_timestamp(void)
{
    return oneday_stress_data.g_last_pressure_data_info.timestamp;
}

void set_last_pressure_data_value(uint8_t value)
{
    oneday_stress_data.g_last_pressure_data_info.value = value;
}

void set_last_pressure_data_timestamp(uint32_t timestamp)
{
    oneday_stress_data.g_last_pressure_data_info.timestamp = timestamp;
}

void set_pressure_threshold(uint16_t mode, uint32_t value)
{
    switch (mode) {
        case DATA_MANAGER_PRESSURE_LOW:
            g_pressure_low_threshold = (uint8_t)value;
            break;
        case DATA_MANAGER_PRESSURE_MEDIUM:
            g_pressure_medium_threshold = (uint8_t)value;
            break;
        case DATA_MANAGER_PRESSURE_HIGH:
            g_pressure_high_threshold = (uint8_t)value;
            break;
        default:
            break;
    }

    printf("%s, mode:%d, threshold:%lu.\n", __func__, mode, value);
}

static uint8_t get_pressure_high_threshold(void)
{
    return g_pressure_high_threshold;
}

static uint8_t get_pressure_medium_threshold(void)
{
    return g_pressure_medium_threshold;
}

static uint8_t get_pressure_low_threshold(void)
{
    return g_pressure_low_threshold;
}

static data_manager_pressure_lvl_t _get_pressure_lvl(uint32_t pressure)
{
    if (pressure >= get_pressure_high_threshold()) {
        return DATA_MANAGER_PRESSURE_HIGH;
    }
    else if (pressure >= get_pressure_medium_threshold()) {
        return DATA_MANAGER_PRESSURE_MEDIUM;
    }
    else if (pressure >= get_pressure_low_threshold()) {
        return DATA_MANAGER_PRESSURE_LOW;
    }
    else {
        return DATA_MANAGER_PRESSURE_RELAX;
    }
}

void reset_pressure_today_data(void)
{
    printf("%s\n", __func__);
    pressure_today_value_init_flag = 0;

    memset(oneday_stress_data.pressure_today_low_every_hour, 0, sizeof(oneday_stress_data.pressure_today_low_every_hour));
    memset(oneday_stress_data.pressure_today_high_every_hour, 0, sizeof(oneday_stress_data.pressure_today_high_every_hour));
    oneday_stress_data.pressure_detected_now = 0;
    set_last_pressure_data_value(0);
    set_last_pressure_data_timestamp(0);
    oneday_stress_data.pressure_today_low = 0;
    oneday_stress_data.pressure_today_high = 0;
    oneday_stress_data.pressure_today_average = 0.0f;
    oneday_stress_data.pressure_relax_count = 0;
    oneday_stress_data.pressure_low_count = 0;
    oneday_stress_data.pressure_mid_count = 0;
    oneday_stress_data.pressure_high_count = 0;
    oneday_stress_data.pressure_today_size = 0;
}

void swap_pressure_today_low_high(uint8_t *low, uint8_t *high, uint8_t val)
{
    printf("==>%s, low: %d, high: %d, val: %d\n", __func__, *low, *high, val);

#if DUMP_PRESSURE_LOG_TO_FILE
    FILE_ID file = FDI_fopen("pressure_log.txt", "ab+");
    printf("==>%s, file: %d\n", __func__, file);

    if (file) {
        char pressure_log[128];
        snprintf(pressure_log, sizeof(pressure_log), "func: %s, line: %d, low: %d, high: %d, val: %d\n", __func__, __LINE__, *low, *high, val);

        FDI_fwrite(pressure_log, strlen(pressure_log), 1, file);
        FDI_fclose(file);
    }
#endif

    if (*low > val || *low == 0) {
        *low = val;
    }

    if (*high < val) {
        *high = val;
    }
}

static void update_pressure_now_and_relate_data(uint8_t pressure, uint32_t second)
{
    sensor_rtc_time time;

    seconds_to_time(convert_utc_to_local_sec_timestamps(second), &time);

    oneday_stress_data.pressure_detected_now = pressure;

    set_last_pressure_data_value(pressure);
    set_last_pressure_data_timestamp(second);

    oneday_stress_data.pressure_today_average = running_avg_update(oneday_stress_data.pressure_today_size, oneday_stress_data.pressure_today_average, (float)pressure);

    swap_pressure_today_low_high(&oneday_stress_data.pressure_today_low, &oneday_stress_data.pressure_today_high, get_last_pressure_data_value());
    swap_pressure_today_low_high(&(oneday_stress_data.pressure_today_low_every_hour[time.tm_hour]), &(oneday_stress_data.pressure_today_high_every_hour[time.tm_hour]), get_last_pressure_data_value());

    data_manager_pressure_lvl_t level = _get_pressure_lvl(pressure);
    if (level == DATA_MANAGER_PRESSURE_RELAX) {
        oneday_stress_data.pressure_relax_count++;
    }
    else if (level == DATA_MANAGER_PRESSURE_LOW) {
        oneday_stress_data.pressure_low_count++;
    }
    else if (level == DATA_MANAGER_PRESSURE_MEDIUM) {
        oneday_stress_data.pressure_mid_count++;
    }
    else if (level == DATA_MANAGER_PRESSURE_HIGH) {
        oneday_stress_data.pressure_high_count++;
    }

    oneday_stress_data.pressure_today_size++;
}

void falcon_process_pressure_data(uint32_t timestamp, uint8_t value)
{
    if (pressure_today_value_init_flag == 0) {
        pressure_today_value_init();
        pressure_today_value_init_flag = 1;
    }

    update_pressure_now_and_relate_data(value, timestamp);
    set_pressure_change_flag(1);
}

#endif
