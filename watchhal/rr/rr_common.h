
#ifndef __HAL_RR_COMMON_H__
#define __HAL_RR_COMMON_H__

#include "falcon_config.h"
#if defined(USE_RR_ALGO) && defined(USE_CONFIG_24H_MONITOR)

void falcon_process_rr_data(uint32_t timestamp, uint32_t value);
void set_rr_change_flag(uint8_t flag);
uint8_t get_rr_change_flag(void);

#endif

#endif
