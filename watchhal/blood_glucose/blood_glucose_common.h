
#ifndef __HAL_BLOOD_GLUCOSE_COMMON_H__
#define __HAL_BLOOD_GLUCOSE_COMMON_H__

#include "falcon_config.h"
#if defined(USE_BG_ALGO) && defined(USE_CONFIG_24H_MONITOR) && (USE_LV_WATCH_BLOOD_GLUCOSE)

void falcon_process_bg_data(uint32_t timestamp, float value);
void set_bg_change_flag(uint8_t flag);
uint8_t get_bg_change_flag(void);

#endif

#endif
