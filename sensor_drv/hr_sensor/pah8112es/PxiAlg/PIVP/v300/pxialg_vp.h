#ifndef PxiAlg_VP_H_
#define PxiAlg_VP_H_

#include <stdint.h>
//#include "report.h"

#if defined(WIN32) && !defined(PXIALG_STATIC_LIB)
#   ifdef PXIALG_EXPORTS
#       define PXIALG_API   __declspec(dllexport)
#   else
#       define PXIALG_API   __declspec(dllimport)
#   endif
#else
#   define PXIALG_API
#endif  // WIN32


#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

PXIALG_API int PxiAlg_VP_GetMemorySize(void);
PXIALG_API uint8_t PxiAlg_VP_Open(int sampling_rate, float omron_sbp, float omron_dbp, float param[8],
                                  int gender, int age, float height, float weight, void *pBuffer);
PXIALG_API uint8_t PxiAlg_VP_Close(void);
PXIALG_API float PxiAlg_VP_Version(void);
PXIALG_API uint8_t PxiAlg_VP_Process(float data, float time_length, int touch_flag);
PXIALG_API uint8_t PxiAlg_VP_MemsProcess(int mems_x, int mems_y, int mems_z, int th);
PXIALG_API uint8_t PxiAlg_VP_MemsProcess_debug(int mems_x, int mems_y, int mems_z, int th, int *std);
PXIALG_API uint8_t PxiAlg_VP_GetMotionFlag(void);
PXIALG_API uint8_t PxiAlg_VP_DecodeProcess(uint32_t data, float time_length, int touch_flag);

PXIALG_API uint8_t PxiAlg_VP_SetTimeoutLength(int length);
PXIALG_API int PxiAlg_VP_SetOperationMode(int mode);
PXIALG_API int PxiAlg_VP_SetAnomalyTime(int second);

PXIALG_API int PxiAlg_VP_GetFeatureNum(void);
PXIALG_API float PxiAlg_VP_GetSignalQuality(void);
PXIALG_API float PxiAlg_VP_GetEstimatePPGSP(void);
PXIALG_API float PxiAlg_VP_GetEstimatePPGDP(void);
PXIALG_API float PxiAlg_VP_GetOverallFeatureHR(void);
PXIALG_API float PxiAlg_VP_GetOverallFeatureDT(void);
PXIALG_API float PxiAlg_VP_GetOverallFeatureT1(void);
PXIALG_API float PxiAlg_VP_GetOverallFeatureAngle(void);
PXIALG_API int PxiAlg_VP_GetAnomalyFlag(void);
PXIALG_API void PxiAlg_VP_GetCalibration(float *cal);

#ifdef __cplusplus
}
#endif // __cplusplus


#endif /* PxiAlg_VP_H_ */
