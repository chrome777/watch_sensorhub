#include "sensor_types.h"
#include "sensorhub_pressure.h"
#include "sensorhub_pressure_common.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "heart.h"
#include "heart_abnormal.h"
#include "oxygen.h"
#include "oxygen_abnormal.h"
#include "hrv_service.h"
#include "sensorhub_rpc_client.h"
#if USE_LV_WATCH_BLOOD_PRESSURE
#include "blood_pressure.h"
#include "blood_pressure_common.h"
#include "blood_pressure_abnormal.h"
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
#include "blood_glucose.h"
#include "blood_glucose_common.h"
#endif
#if USE_LV_WATCH_RR
#include "rr.h"
#include "rr_common.h"
#include "rr_abnormal.h"
#endif
#if USE_LV_WATCH_HRV
#include "hrv_24h.h"
#include "hrv_24h_common.h"
#endif

#include "shub_rpc_ap.h"

#ifdef USE_CONFIG_24H_MONITOR

/*
 * save one data size  = sizeof(sensortype) + sizeof(struct sensor_dat_point_t) = 26.
 * one hour data = 6 hr + 2 spo2 + 3 stress = 11 * 26 = 286bytes.
 * mcu request shub data for sync and save file per hour.
 * so rb buf is 512 bytes.
 */
#define RB_BUF_SIZE_MAX  512

static char oneday_sensor_buf[RB_BUF_SIZE_MAX];
static tsrb_t oneday_sensor_rb;

void init_hr_sensor_rb(void)
{
    tsrb_init(&oneday_sensor_rb, oneday_sensor_buf, RB_BUF_SIZE_MAX);
}

static void wt_send_sensor_result(tsrb_t *rb)
{
    if (rb == NULL || tsrb_empty(rb)) {
        printf("[%s], no sensor result in rb!\n", __func__);
        return;
    }

    SensorDevice *dev = get_current_hr_sensor_device();
    if (dev->tag == TAG_HEART && sensor_get_sport_status()) {
        return;
    }

    uint32_t size = tsrb_avail(rb);
    char *buf = (char *)malloc(size);
    if (!buf) {
        SENSOR_ASSERT(0);
    }

    tsrb_get(rb, buf, size);

    sensorhub_rpc_send_buffer_data(buf, size);
    free(buf);
    buf = NULL;
}

/*
 * spo2/bp/stress only measure once wneh enter app.
 * regard result as bg result.
 * so save data to cache and write file once.
 */
void save_data_to_rb(int16_t sensor_type, struct sensor_dat_point_t *points, uint32_t cnt)
{
    if (!points || cnt == 0) {
        SENSOR_ASSERT(0);
    }

    char *p = (char *)points;
    int16_t type = sensor_type;
    switch (sensor_type) {
        case PpgSpo2:
            type = AsrBgPpgSpo2;
            break;
        case AsrPpgBp:
            type = AsrBgPpgBp;
            break;
        case AsrPpgBg:
            type = AsrBgPpgBg;
            break;
        case AsrPpgPressure:
            type = AsrBgPpgPressure;
            break;
        default:
            break;
    }

    tsrb_t *rb = &oneday_sensor_rb;
    uint32_t data_len = cnt * (sizeof(struct sensor_dat_point_t) + sizeof(int16_t));

    if (rb->size - tsrb_avail(rb) < data_len) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "sensortype %d rb is full!", sensor_type);
        wt_send_sensor_result(rb);
    }

    for (uint32_t i = 0; i < cnt; i++) {
        tsrb_add(rb, (char *)&type, sizeof(type));
        tsrb_add(rb, p, sizeof(struct sensor_dat_point_t));
        p += sizeof(struct sensor_dat_point_t);
    }
}

void wt_report_buffer_data(void)
{
    wt_send_sensor_result(&oneday_sensor_rb);
}

uint32_t wt_get_sensor_one_day_data_size(uint32_t tag)
{
    uint32_t size = 0;

    switch (tag) {
#ifdef USE_HR_ALGO
        case TAG_HEART:
            size = get_hr_oneday_data_size();
            break;
#endif
#ifdef USE_SPO2_ALGO
        case TAG_SPO2:
            size = get_spo2_oneday_data_size();
            break;
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
        case TAG_PRESSURE:
            size = get_stress_oneday_data_size();
            break;
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
        case TAG_BP:
            size = get_bp_oneday_data_size();
            break;
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
        case TAG_GLU:
            size = get_bg_oneday_data_size();
            break;
#endif
#if defined(USE_RR_ALGO) && (USE_LV_WATCH_RR)
        case TAG_RR:
            size = get_rr_oneday_data_size();
            break;
#endif
#if defined(USE_HRV_ALGO) && (USE_LV_WATCH_HRV)
        case TAG_HRV:
            size = get_hrv_oneday_data_size();
            break;
#endif
        default:
            break;
    }

    return size;
}

void *wt_get_sensor_one_day_data(uint32_t tag)
{
    void *data = NULL;

    switch (tag) {
#ifdef USE_HR_ALGO
        case TAG_HEART:
            data = get_hr_oneday_data();
            break;
#endif
#ifdef USE_SPO2_ALGO
        case TAG_SPO2:
            data = get_spo2_oneday_data();
            break;
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
        case TAG_PRESSURE:
            data = get_stress_oneday_data();
            break;
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
        case TAG_BP:
            data = get_bp_oneday_data();
            break;
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
        case TAG_GLU:
            data = get_bg_oneday_data();
            break;
#endif
#if defined(USE_RR_ALGO) && (USE_LV_WATCH_RR)
        case TAG_RR:
            data = get_rr_oneday_data();
            break;
#endif
#if defined(USE_HRV_ALGO) && (USE_LV_WATCH_HRV)
        case TAG_HRV:
            data = get_hrv_oneday_data();
            break;
#endif
        default:
            break;
    }

    return data;
}

void wt_sync_sensor_one_day_data(uint32_t tag, void *data, uint32_t size)
{
    char *buf = wt_get_sensor_one_day_data(tag);

    if (buf == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s], sensor [%ld] data is NULL!", __func__, tag);
        return;
    }

    memcpy(buf, data, size);
}

void wt_reset_sensor_oneday_data(void)
{
#ifdef USE_HR_ALGO
    reset_heart_rate_today_data();
#endif
#ifdef USE_SPO2_ALGO
    reset_oxygen_today_data();
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
    reset_pressure_oneday_data();
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
    reset_blood_glucose_today_data();
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
    reset_blood_pressure_today_data();
#endif
#if defined(USE_RR_ALGO) && (USE_LV_WATCH_RR)
    reset_rr_today_data();
#endif
#if defined(USE_HRV_ALGO) && (USE_LV_WATCH_HRV)
    reset_hrv_today_data();
#endif
}

void wt_send_oneday_sensor_data(uint32_t tag)
{
    if (tag == TAG_HEART && sensor_get_sport_status()) {
        /* 如果运动中，不发sensor的数据， 不打断运动的正常发送 */
        return;
    }

    int data_change_flag = 0;

    switch (tag) {
#ifdef USE_HR_ALGO
        case TAG_HEART:
            if (get_hr_change_flag()) {
                data_change_flag = 1;
                set_hr_change_flag(0);
            }
            break;
#endif
#ifdef USE_SPO2_ALGO
        case TAG_SPO2:
            if (get_spo2_change_flag()) {
                data_change_flag = 1;
                set_spo2_change_flag(0);
            }
            break;
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
        case TAG_PRESSURE:
            if (get_pressure_change_flag()) {
                data_change_flag = 1;
                set_pressure_change_flag(0);
            }
            break;
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
        case TAG_BP:
            if (get_bp_change_flag()) {
                data_change_flag = 1;
                set_bp_change_flag(0);
            }
            break;
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
        case TAG_GLU:
            if (get_bg_change_flag()) {
                data_change_flag = 1;
                set_bg_change_flag(0);
            }
            break;
#endif
#if defined(USE_RR_ALGO) && (USE_LV_WATCH_RR)
        case TAG_RR:
            if (get_rr_change_flag()) {
                data_change_flag = 1;
                set_rr_change_flag(0);
            }
            break;
#endif
#if defined(USE_HRV_ALGO) && (USE_LV_WATCH_HRV)
        case TAG_HRV:
            if (get_hrv_change_flag()) {
                data_change_flag = 1;
                set_hrv_change_flag(0);
            }
            break;
#endif
        default:
            break;
    }

    if (data_change_flag == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s], sensor [%ld] data is no change!", __func__, tag);
        return;
    }

    char *data = wt_get_sensor_one_day_data(tag);
    uint32_t size = wt_get_sensor_one_day_data_size(tag);

    if (!data || !size) {
        return;
    }

    sensorhub_rpc_send_oneday_sensor_data((uint16_t)tag, data, size);
}

void wt_send_all_oneday_sensor_data(void)
{
#ifdef USE_HR_ALGO
    wt_send_oneday_sensor_data(TAG_HEART);
#endif
#ifdef USE_SPO2_ALGO
    wt_send_oneday_sensor_data(TAG_SPO2);
#endif
#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))
    wt_send_oneday_sensor_data(TAG_PRESSURE);
#endif
#if defined(USE_BG_ALGO) && (USE_LV_WATCH_BLOOD_GLUCOSE)
    wt_send_oneday_sensor_data(TAG_GLU);
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
    wt_send_oneday_sensor_data(TAG_BP);
#endif
#if defined(USE_RR_ALGO) && (USE_LV_WATCH_RR)
    wt_send_oneday_sensor_data(TAG_RR);
#endif
#if defined(USE_HRV_ALGO) && (USE_LV_WATCH_HRV)
    wt_send_oneday_sensor_data(TAG_HRV);
#endif
}

void set_abnormal_param(void *data, uint32_t size)
{
    uint16_t tag = *(uint16_t *)data;
    switch (tag) {
#ifdef USE_HR_ALGO
        case TAG_HEART:
            init_hr_abnormal_param(data, size);
            break;
#endif
#ifdef USE_SPO2_ALGO
        case TAG_SPO2:
            init_spo2_abnormal_param(data, size);
            break;
#endif
#if defined(USE_VP_ALGO) && (USE_LV_WATCH_BLOOD_PRESSURE)
        case TAG_BP:
            init_bp_abnormal_param(data, size);
            break;
#endif
#if defined(USE_RR_ALGO) && (USE_LV_WATCH_RR)
        case TAG_RR:
            init_rr_abnormal_param(data, size);
            break;
#endif
        default:
            break;
    }
}

void report_abnormal_data(uint32_t tag, uint32_t timestamp, uint32_t data)
{
    sensorhub_rpc_send_abnormal_data(tag, timestamp, data);
}

#endif
