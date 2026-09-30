#ifndef WT_SENSORHUB_PRESSURE_H
#define WT_SENSORHUB_PRESSURE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "falcon_config.h"
#include "sensorhub_task.h"
#include "sensorhub_24h_task.h"
#include "sensorhub_private.h"

#if defined(USE_SDNN_ALGO) || (defined(USE_HRV_SERVICE_ALGO) && defined(USE_RRI_ALGO))

typedef struct {
    uint8_t value;
    uint32_t timestamp;
} last_pressure_data_info_t;

typedef struct {
    uint8_t pressure_today_low;
    uint8_t pressure_today_high;
    uint8_t pressure_today_low_every_hour[25];
    uint8_t pressure_today_high_every_hour[25];
    uint8_t pressure_detected_now;
    uint32_t pressure_relax_count;
    uint32_t pressure_low_count;
    uint32_t pressure_mid_count;
    uint32_t pressure_high_count;
    uint32_t pressure_today_size;
    float pressure_today_average;
    last_pressure_data_info_t g_last_pressure_data_info;
} oneday_stress_data_t;

extern char pressure_today_value_init_flag;
extern oneday_stress_data_t oneday_stress_data;

void *get_stress_oneday_data(void);
uint32_t get_stress_oneday_data_size(void);
void reset_pressure_oneday_data(void);
void falcon_save_pressure_data(unsigned stress, bool in_24h);
void pressure_today_value_init(void);
void falcon_save_pressure_data(unsigned stress, bool in_24h);

#endif

#ifdef __cplusplus
}
#endif

#endif /*WT_SENSORHUB_PRESSURE_H*/
