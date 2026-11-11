#ifndef __SENSOR_ACTIVITY_RECOGNIZER_API_H__
#define __SENSOR_ACTIVITY_RECOGNIZER_API_H__

#include "sensorhub.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void (*handle_sleep_rri_event)(uint32_t value);
    uint32_t (*get_sleep_input_data_flag)(void);
    void (*send_sleep_input_data)(uint32_t data_size, char *data);
} sensor_algo_activity_recognizer_external_ops_t;

void sensor_algo_activity_recognizer_register_external_ops(const sensor_algo_activity_recognizer_external_ops_t *ops);
void sensor_algo_activity_recognizer_init_api(SensorType type);
void sensor_algo_activity_recognizer_reset_api(SensorType type);
void sensor_algo_activity_recognizer_tsrb_init(Sensor_Item *item);
void sensor_algo_activity_recognizer_cleanup_api(SensorType type);
void sensor_algo_activity_recognizer_process_api(SensorType type, void *data, uint32_t size);
void sensor_algo_activity_set_sleep_peak_detection_threshold(SensorType type, float *param, uint32_t param_num);
bool get_sensor_algo_activity_recognizer_is_sleeping(void);
void open_rri();
void close_rri();
bool is_static_motion_state(void);
#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_ACTIVITY_RECOGNIZER_API_H__ */
