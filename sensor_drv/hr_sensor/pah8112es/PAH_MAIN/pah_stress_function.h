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

#ifndef __pah_stress_function_h__
#define __pah_stress_function_h__

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "pah_driver_types.h"

int pah8series_ppg_dri_STRESS_init(void);
void pah8series_ppg_dri_STRESS_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp, pah_ppg_data_t *ppg_data);

void pah8series_ppg_polling_STRESS_init(void);
void pah8series_ppg_polling_STRESS_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button);

void pah8series_ppg_STRESS_start(void);
void pah8series_ppg_STRESS_stop(void);

/**
 * @brief Alg cal function
 *
 * When FIFO Data read success, please call this function.
 * This Function will run pixart stress alg.
 *
 * @return None.
 */
void stress_alg_task(int grade, pah_ppg_data_t *ppg_data);

#endif // header guard
