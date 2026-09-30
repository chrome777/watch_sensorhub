#ifndef WT_SENSORHUB_PRESSURE_COMMON_H
#define WT_SENSORHUB_PRESSURE_COMMON_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "sensor_types.h"

#define DUMP_PRESSURE_LOG_TO_FILE 0

typedef enum {
    DATA_MANAGER_PRESSURE_RELAX,        /* 放松 */
    DATA_MANAGER_PRESSURE_LOW,          /* 低压力 */
    DATA_MANAGER_PRESSURE_MEDIUM,       /* 中压力 */
    DATA_MANAGER_PRESSURE_HIGH,         /* 高压力 */
    DATA_MANAGER_PRESSURE_LEVEL_MAX,
} data_manager_pressure_lvl_t;

void reset_pressure_today_data(void);
uint8_t get_last_pressure_data_value(void);
uint32_t get_last_pressure_data_timestamp(void);
void set_last_pressure_data_value(uint8_t value);
void set_last_pressure_data_timestamp(uint32_t timestamp);
void falcon_process_pressure_data(uint32_t timestamp, uint8_t value);
void swap_pressure_today_low_high(uint8_t *low, uint8_t *high, uint8_t val);
void set_pressure_change_flag(uint8_t flag);
uint8_t get_pressure_change_flag(void);
void set_pressure_threshold(uint16_t mode, uint32_t value);

#ifdef __cplusplus
}
#endif

#endif
