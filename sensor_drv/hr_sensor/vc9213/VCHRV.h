/*
 * HRV.h
 *
 *  Created on: 2017年9月11日
 *      Author: chenzhifei
 */

#ifndef _VCHRV_H_
#define _VCHRV_H_

#include <stdint.h>
#include "algo.h"

typedef struct
{
	int32_t x;
	int32_t y;
	int32_t z;
}HRVAxesData_t_HRV;

typedef struct _HRV_oneOrderBP_t
{
	int32_t hpFuc;
	int32_t lpOutput;
}HRV_oneOrderBP_t_HRV;

typedef enum
{
	state_isNoCal				= 0,
	state_isCaling				= 1,
	state_isCalFinish			= 2,
	state_isCalFail				= 3,
	state_upSampling			= 4,
}HRVState_t;

typedef struct
{
	HRVState_t		state;
    int32_t         RRI;
	int32_t			SDNN;
    int32_t         STRESS;
}HRVResult_HRV;

void HRVStartInit(void);
HRVResult_HRV VCHRVProcess(AlgoInputData_t *HRVInputData, AlgoOutputData_t *hrAlgoOutput,int32_t pattern);
char* version_info_HRV(void);
#endif /* APP_VC8201_HRV_H_ */
