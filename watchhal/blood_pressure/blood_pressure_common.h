
#ifndef __HAL_BLOOD_PRESSURE_COMMON_H__
#define __HAL_BLOOD_PRESSURE_COMMON_H__

#include "falcon_config.h"
#if defined(USE_VP_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_PRESSURE)

void falcon_process_bp_data(uint32_t timestamp, uint16_t sbp, uint16_t dbp);
void set_bp_change_flag(uint8_t flag);
uint8_t get_bp_change_flag(void);

#endif

#endif
