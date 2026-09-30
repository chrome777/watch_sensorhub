#ifndef __HAL_OXYGEN_COMMON_H__
#define __HAL_OXYGEN_COMMON_H__

#if defined (USE_SPO2_ALGO) && defined (USE_CONFIG_24H_MONITOR)

void falcon_process_oxygen_data(uint32_t timestamp, uint8_t value);
void set_spo2_change_flag(uint8_t flag);
uint8_t get_spo2_change_flag(void);

#endif

#endif
