/*==============================================================================
* Edit History
*
* This section contains comments describing changes made to the module. Notice
* that changes are listed in reverse chronological order. Please use ISO format
* for dates.
*
* when       who       what, where, why
* ---------- ---       -----------------------------------------------------------
* 2016-04-29 bell      Initial revision.
   ==============================================================================*/

#ifndef __pah_hrv_function_h__
#define __pah_hrv_function_h__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "pah_815x_data_types.h"

bool  report_fifo_data_hrv(uint32_t ppg_timestamp,
                           uint32_t time_period,
                           uint32_t *ppg_data,
                           uint8_t ppg_size,
                           uint8_t ch_num,
                           int16_t *acc_data,
                           uint8_t acc_size,
                           float *SDNN_out,
                           uint8_t *HR_out,
                           float *SDNN_singal_quality_out,
                           uint8_t *AnomalyFlag_out,
                           uint8_t *got_sdnn,
                           uint8_t *got_time_out,
                           uint8_t is_touched);

void hrv_algorithm_close(void);
/*void hrv_algorithm_init(void); */
bool hrv_data_into_hrv_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, float *HRV_out, uint8_t *HRV_withHR, float *HRV_singal_quality, uint8_t *HRV_Anomaly, uint8_t *got_hrv, uint8_t *got_time_out, uint8_t *ppg_work_status);

#endif // header guard
