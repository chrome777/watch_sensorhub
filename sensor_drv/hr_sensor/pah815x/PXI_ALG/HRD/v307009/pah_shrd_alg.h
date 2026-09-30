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

#ifndef __pah_shrd_alg_h__
#define __pah_shrd_alg_h__


#include <stdbool.h>
#include <stdint.h>
#include <string.h>




bool  report_fifo_data_shrd(
uint32_t ppg_timestamp,     
uint32_t time_period, 
uint32_t *ppg_data,
uint32_t ppg_size,
uint32_t ch_num,
int16_t *acc_data,
uint8_t acc_size, 
uint8_t is_touched,
float *hr_out, 
float *hr_grader_out, 
uint8_t log_data_en
);




void shrd_algorithm_init(void);
void shrd_algorithm_close(void);
bool hr_data_into_shr_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, uint8_t *hr_out, uint8_t *hr_trust_level_out, uint8_t *ppg_work_status);

#endif  // header guard

