#ifndef _STRESS_ESTIMATE_
#define _STRESS_ESTIMATE_

#include "sensorhub.h"

#if (defined SENSOR_HUB_APP && defined USE_HRV_SERVICE_ALGO)

#include <stdint.h>

typedef struct {
    uint64_t timestamp;
    float rri;
    float acc;
} stress_sensor_data_t;

#define RRINTERVNUM 50/*the number of RRIs */

typedef enum {
    NORMAL              = 0,    /*正常 */
    PREMATURE           = 1,    /*早博 */
    ATRIAL_FIBRILLATION = 2,    /*房颤 */
    TACHYCARDIA         = 3,    /*心动过速 */
    BRADYCARDIA         = 4     /*心动过缓 */
}Arrhythmia;

typedef struct strsR {
    float ANSBalance;
    unsigned PsyStress;
    unsigned PhiStress;
    unsigned StressIndex;    /*综合压力指数 对应HRV值 */
    unsigned AntiStress;
    unsigned HeartFunAge;
    Arrhythmia ARR;
}StressAssess;

typedef void (*HRV_CB)(StressAssess hrv);

void HRV_Register_Callback(HRV_CB cb);          /* register callback function */
void Global_Init(unsigned int gen, unsigned int age_var);
void HRV_Init(void);
void HRV_Data_In(stress_sensor_data_t sensorData, StressAssess *result);

#endif

#endif
