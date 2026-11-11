#ifndef __HAL_SENSOR_HUB_24H_TASK_H__
#define __HAL_SENSOR_HUB_24H_TASK_H__

#include "falcon_config.h"
#include "sensorhub_private.h"
#include "sensorhub_interface.h"
#include "sensor.h"
#include "sensor_heartrate_api.h"
#include "sensorhub_rpc.h"

#ifdef USE_CONFIG_24H_MONITOR

typedef struct {
    uint8_t callback_times;
    uint8_t callback_value;
} stress_serivce_info_t;

typedef enum {
    SENSOR_24H_TYPE_OXYGEN = 0,
    SENSOR_24H_TYPE_HEART_RATE,
    SENSOR_24H_TYPE_PRESSURE,
    SENSOR_24H_TYPE_BLOOD_PRESSURE,
    SENSOR_24H_TYPE_BLOOD_GLUCOSE,
    SENSOR_24H_TYPE_METABOLIC,
    SENSOR_24H_TYPE_RR,
    SENSOR_24H_TYPE_HRV,
} sensor_24h_type_t;

typedef enum {
    SAMPLE_SIMPLE,
    SAMPLE_DETAIL,
} sample_mode_t;

extern const sensor_24h_t Oxygen_24H_Type;
extern const sensor_24h_t Heart_Rate_24H_Type;
extern const sensor_24h_t Pressure_24H_Type;
extern const sensor_24h_t Blood_Pressure_24H_Type;
extern const sensor_24h_t Blood_Glucose_24H_Type;
extern const sensor_24h_t Rr_24H_Type;
extern const sensor_24h_t Hrv_24H_Type;

typedef enum  {
    FALCON_SENSORHUB_24H_NONE = 0,
    FALCON_SENSORHUB_24H_WORK,
    FALCON_SENSORHUB_24H_RELEASE,
    FALCON_SENSORHUB_SLEEP_RRI,
    FALCON_SENSORHUB_SET_24H_PERIOD,
} FalconSensorhub24TaskCmd;

sensor_24h_t get_work_flag_queue(void);
void set_pressure_open_status(bool status);
bool get_pressure_open_status(void);
void set_pressure_callback_times(uint8_t times);
void add_pressure_callback_times(uint8_t times);
uint8_t get_pressure_callback_times(void);
void set_pressure_callback_value(uint8_t value);
uint8_t get_pressure_callback_value(void);
bool get_24h_ever_save_data_flag(void);
void set_24h_ever_save_data_flag(bool flag);
uint8_t get_pressure_callback_value(void);
void release_oxygen_sensorhub_24h_cb(void *param);
void release_heartrate_sensorhub_24h_cb(void *param);
void release_pressure_sensorhub_24h_cb(void *param);
#if USE_LV_WATCH_BLOOD_PRESSURE
void release_blood_pressure_sensorhub_24h_cb(void *param);
#endif
#if USE_LV_WATCH_BLOOD_GLUCOSE
void release_blood_glucose_sensorhub_24h_cb(void *param);
#endif
void release_rr_sensorhub_24h_cb(void *param);
void release_hrv_sensorhub_24h_cb(void *param);
int falcon_heartrate_sensorhub_24h_callback(void *data, size_t size, void *cookie);
float running_avg_update(uint32_t count, float mean, float new_value);
void start_24h_monitor(sensor_24h_t type);
void close_24h_monitor(sensor_24h_t type);
void set_24h_monitor_period(sensor_24h_t type, uint32_t period);
void set_24h_monitor_timeout(sensor_24h_t type, uint32_t timeout);
void set_foreground_sensorhub_start(sensor_24h_t type_24h);
void set_foreground_sensorhub_release(sensor_24h_t type_24h);
void set_24h_monitor_attribute(sensor_24h_t type, shub_24h_monitor_attribute_event_t event, uint32_t value);
uint32_t get_heart_rate_24h_period(void);
uint32_t get_oxygen_24h_period(void);
uint32_t get_blood_pressure_24h_period(void);
uint32_t get_rr_24h_period(void);

sensor_24h_t sensor_type_convert_to_24_type(SensorType sensor_type);
void disable_24h_sensorhub_detect(sensor_24h_type_t type_24h);
void set_heart_rate_sample_mode(sample_mode_t sample_mode);
sample_mode_t get_heart_rate_sample_mode(void);
void set_ppg_measure_highest(uint8_t highest);

void lasting_24h_timer_handle_sleep_rri_event(uint32_t value);
void lasting_24h_task_send_event(uint16_t cmd, void *param);

int hr_sensor_24h_handle(bool on, SensorType type, int period, rpc_shub_reply_data_t *p, rpc_reply_t *reply);

#endif
#endif
