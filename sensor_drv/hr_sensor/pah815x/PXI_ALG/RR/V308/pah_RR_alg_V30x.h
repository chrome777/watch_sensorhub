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

#ifndef __pah_rr_alg_V30X_h__
#define __pah_rr_alg_V30X_h__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "pah_815x_data_types.h"

bool  report_fifo_data_rr_2(uint32_t ppg_timestamp,
                            uint32_t time_period,
                            uint32_t *ppg_data,
                            uint8_t ppg_size,
                            uint8_t ch_num,
                            int16_t *acc_data,
                            uint8_t acc_size,
                            int *RR_out,
                            float *RRI,
                            uint8_t is_touched);

void rr_2_algorithm_close(void);
bool rr_data_into_rr_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, int *RR_out_2, float *RRI_out_2, uint8_t *ppg_work_status);

#endif // header guard
