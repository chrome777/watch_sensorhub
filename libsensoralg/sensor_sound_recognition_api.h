#ifndef __SENSOR_SOUND_RECOGNITION_API_H__
#define __SENSOR_SOUND_RECOGNITION_API_H__

#include "sensor_algo_api.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SOUND_TYPE_UNKONW = 0,
    SOUND_TYPE_HANDWASHING,
    SOUND_TYPE_SNORING,
    SOUND_TYPE_COMMAND,
    SOUND_TYPE_MAX,
} sound_type_t;

typedef enum {
    SOUND_RECOG_RESULT_UNKONW = 0,
    SOUND_RECOG_RESULT_HANDWASHING,
    SOUND_RECOG_RESULT_SNORING,
    SOUND_RECOG_RESULT_COMMAND,
    SOUND_RECOG_RESULT_MAX,
} sound_recog_result_t;

typedef enum {
    SOUND_MODE_UNKONW = 0,
    SOUND_MODE_SINGLE,
    SOUND_MODE_CONTINUOUS,
} sound_data_mode_t;

typedef enum {
    SOUND_SAMP_RATE_8000HZ   = 8000,
    SOUND_SAMP_RATE_16000HZ  = 16000,
} sound_samp_rate_t;

// To ensure detection accuracy, a single detection includes multiple frames, and adjacent frames overlap.
typedef struct {
    sound_type_t sound_type;
    sound_data_mode_t mode;
    uint8_t frame_num;
    uint16_t frame_len;
    uint16_t overlap_len;
    uint8_t data_elem_size;     // size of one data, eg: int16_t is 2 bytes
    uint32_t data_total_size;
    uint16_t samp_rate;
} sound_recog_algo_t;

void sensor_sound_recognition_init_api(SensorType type);

void sensor_sound_recognition_process_api(SensorType type, void *data, uint32_t size);

void sensor_sound_recognition_clean_up_api(SensorType type);

void sensor_sound_recognition_tsrb_init(Sensor_Item *item);

#ifdef __cplusplus
}
#endif

#endif
