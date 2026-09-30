#ifndef _HRV_SERVICE_
#define _HRV_SERVICE_

#include "stress_estimate.h"

#if (defined SENSOR_HUB_APP && defined USE_HRV_SERVICE_ALGO)

#include <stdbool.h>

void hrv_service_init(void);

typedef void (*hrv_callback_t)(Arrhythmia hrv);
typedef void (*stress_callback_t)(unsigned stress);

/*gen: 1 man, 0:woman */
/*stop_xxx_serivce不要在cb中调用，发消息出去调用 */
bool open_hrv_serivce(hrv_callback_t cb, unsigned int gen, unsigned int age_var);
bool stop_hrv_serivce(void);
bool open_stress_serivce(stress_callback_t cb, unsigned int gen, unsigned int age_var);
bool stop_stress_serivce(void);
bool hrv_service_is_open(void);

void hrv_stress_init(hrv_callback_t hrv_func_cb, stress_callback_t stress_func_cb, unsigned int gen, unsigned int age_var);
void hrv_stress_uninit(void);

#endif

#endif
