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

#ifndef __pah_one_key_measurement_alg_2_h__
#define __pah_one_key_measurement_alg_2_h__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

bool report_fifo_data_one_key_measurement_2(uint32_t ppg_timestamp,
                                            uint32_t time_period,
                                            uint32_t *fifo_data,
                                            uint32_t fifo_data_num_per_ch,
                                            uint32_t ch_num,
                                            int16_t *acc_data,
                                            uint8_t acc_size,
                                            uint8_t *got_sdnn,
                                            uint8_t is_touched);

void one_key_measurement_2_calculate_run(void);
void one_key_measurement_2_init(void);
void one_key_measurement_2_close(void);

#endif // header guard
