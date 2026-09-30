/*==============================================================================
* Edit History
*
* This section contains comments describing changes made to the module. Notice
* that changes are listed in reverse chronological order. Please use ISO format
* for dates.
*
* when       who       what, where, why
* ---------- ---       -----------------------------------------------------------
* 2016-12-30 bh        - Move Setting config. and  MODE DEFINITION
* 2016-09-26 bh        - Initial revision.
   ==============================================================================*/

#ifndef __pah815x_data_types_h__
#define __pah815x_data_types_h__

#include "pah_815x_config.h"

typedef struct {
    uint8_t frame_count;
    uint32_t time;
    uint8_t touch_flag;
    uint32_t nf_ppg_channel;
    uint32_t nf_ppg_per_channel;
    int32_t *ppg_data;
    uint32_t nf_mems;
    int16_t *mems_data;
} pah_815x_data_t;

#endif // header guard
