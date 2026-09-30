#ifndef SENSOE_HEARTRATE_API_H_
#define SENSOE_HEARTRATE_API_H_

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

#if ((defined SENSOR_HUB_APP) && (!defined ALGO_SUPPORT_HEARTRATE_FUNC))
#define HEARTRATE_BUF_SIZE_MAX    16384
#else
#define HEARTRATE_BUF_SIZE_MAX    512
#endif

void sensor_algo_heartrate_init(SensorType type);
void sensor_algo_heartrate_tsrb_init(Sensor_Item *item);
void sensor_algo_heartrate_clean_up(SensorType type);
void sensor_algo_heartrate_process(SensorType type, void *data, uint32_t size);
void hr_sensor_device_register(SensorDevice *dev);
SensorDevice *get_current_hr_sensor_device(void);
void set_start_gsensor_data_to_hr_sensor_flag(uint8_t flag);
uint8_t get_start_gsensor_data_to_hr_sensor_flag(void);
void drop_gsensor_data_in_hr_ring_buf(uint32_t size);
void add_gsensor_data_to_hr_ring_buf(char *data, uint8_t size);
uint32_t get_gsensor_data_count_from_hr_ring_buf(void);
void get_gsensor_data_from_hr_ring_buf(uint32_t data_count, char *data_buf);
uint8_t is_valid_hr_result(void);
void set_wear_check_enable_flag(uint8_t value);
uint8_t get_wear_check_enable_flag(void);
uint8_t wear_check_by_hr_check(void);
uint32_t get_sensor_support_mode(uint16_t tag);
void fill_debug_data(SensorDevice *dev, void *hr_ppg_data, void *acc_data, uint32_t acc_num, uint64_t last_timestamp);
void finish_debug_data(SensorDevice *dev);
void update_wear_status_to_ap(SensorDevice *dev, bool always_output);
uint8_t judge_sensor_type_is_24h(uint16_t type);
void set_last_valid_heartrate_result(uint8_t value);
uint8_t get_last_valid_heartrate_result(void);
void set_bg_hr_is_valid(uint8_t is_valid);
uint8_t get_bg_hr_is_valid(void);
SensorType get_cur_sensor_type(void);
uint8_t get_sleep_need_rri(void);

#ifdef SENSOR_HUB_APP
void set_ir_touch_source(int flag);
bool wear_watch_is_offwrist(void);
#endif

#ifdef __cplusplus
}
#endif

#endif
