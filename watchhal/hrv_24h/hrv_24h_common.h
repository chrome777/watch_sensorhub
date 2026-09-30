
#ifndef __HAL_HRV_COMMON_H__
#define __HAL_HRV_COMMON_H__

#include "falcon_config.h"
#if defined(USE_HRV_ALGO) && defined(USE_CONFIG_24H_MONITOR)

void falcon_process_hrv_data(uint32_t timestamp, uint32_t value);
void set_hrv_change_flag(uint8_t flag);
uint8_t get_hrv_change_flag(void);

#endif

#endif
