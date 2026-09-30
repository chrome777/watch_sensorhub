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

#ifndef __pah_spo2_alg_h__
#define __pah_spo2_alg_h__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

bool report_fifo_data_spo2(uint32_t ppg_timestamp,
                           uint32_t time_period,
                           uint32_t *fifo_data,
                           uint32_t fifo_data_num_per_ch,
                           uint32_t ch_num,
                           int16_t *acc_data,
                           uint8_t acc_size,
                           uint8_t *got_time_out,
                           uint8_t is_touched,
                           uint8_t spo2_Optimize_Enable);

/*void spo2_algorithm_calculate_run(void); */
void spo2_algorithm_init(void);
void spo2_algorithm_close(void);
bool spo2_data_into_spo2_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, uint8_t *got_time_out, uint8_t *ppg_work_status);

#endif // header guard
