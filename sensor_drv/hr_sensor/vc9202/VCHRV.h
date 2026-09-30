/*
 * HRV.h
 *
 *  Created on: 2017年9月11日
 *      Author: chenzhifei
 */

#ifndef _VCHRV_H_
#define _VCHRV_H_

#include <stdint.h>
//#include "HRVCalsdnn_HRV.h"
//#include "HRVNNinterval_HRV.h"
#include "algo.h"

typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
}HRVAxesData_t_HRV;

typedef enum {
    state_isNoCal       = 0,
    state_isCaling      = 1,
    state_isCalFinish   = 2,
    state_isCalFail     = 3,
    state_upSampling    = 4,
}HRVState_t;

typedef struct {
    HRVState_t state;
    int32_t RRI;
}HRVResult_RRI;

void RRIStartInit(void);
HRVResult_RRI HRVProcess(AlgoInputData_t *HRVInputData, AlgoOutputData_t *hrAlgoOutput);
char *version_info_RRI100Hz(void);
#endif
