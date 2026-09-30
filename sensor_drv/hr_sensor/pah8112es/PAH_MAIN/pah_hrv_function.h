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
#include "../PAH8112/pah_driver_types.h"

int pah8series_ppg_dri_HRV_init(void);
void pah8series_ppg_dri_HRV_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp);

void pah8series_ppg_polling_HRV_init(void);
void pah8series_ppg_polling_HRV_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button);

void pah8series_ppg_HRV_start(void);
void pah8series_ppg_HRV_stop(void);

/**
 * @brief Alg cal function
 *
 * When FIFO Data read success, please call this function.
 * This Function will run pixart hrv alg.
 *
 * @return None.
 */
void hrv_alg_task(void);        /*V2.5 */

#endif // header guard
