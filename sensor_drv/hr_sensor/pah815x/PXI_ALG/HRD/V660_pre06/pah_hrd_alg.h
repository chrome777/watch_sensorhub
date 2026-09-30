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

#ifndef __pah_hrd_alg_h__
#define __pah_hrd_alg_h__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

void hr_algorithm_init(void);
void hr_algorithm_close(void);
bool hr_data_into_hr_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, uint8_t *hr_out, uint8_t *hr_trust_level_out, uint8_t *ppg_work_status);

#endif // header guard
