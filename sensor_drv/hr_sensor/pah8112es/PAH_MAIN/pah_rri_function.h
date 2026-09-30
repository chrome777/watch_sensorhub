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

#ifndef __pah_rri_function_h__
#define __pah_rri_function_h__


#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "../PAH8112/pah_driver_types.h"

int pah8series_ppg_dri_RRI_init(void);
void pah8series_ppg_dri_RRI_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp, pah_ppg_data_t *ppg_data);

void pah8series_ppg_polling_RRI_init(void);
void pah8series_ppg_polling_RRI_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button );

void pah8series_ppg_RRI_start(void);
void pah8series_ppg_RRI_stop(void);

bool rri_alg_task(pah_ppg_data_t *ppg_data);

#endif  // header guard
