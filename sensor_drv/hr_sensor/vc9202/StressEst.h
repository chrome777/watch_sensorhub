
#ifndef _STRESS_EST_H
#define _STRESS_EST_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t strData;
    int32_t errType;
}StressOutputData_t;

void StressEst_Init(int32_t ScoreRef);
void StressEst_Input(int32_t HRdata, int32_t Reliability, int32_t xAxis, int32_t ppgSample);
void StressEst_Output(StressOutputData_t *pOutputData);
char *version_info_Stress(void);
#endif /* _STRESS_EST_H */
