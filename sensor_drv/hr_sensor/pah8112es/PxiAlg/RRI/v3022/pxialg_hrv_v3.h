#ifndef _PXIALG_HRV_v3_
#define _PXIALG_HRV_v3_

#if defined(WIN32) && !defined(PXIALG_STATIC_LIB)
#ifdef PXIALG_EXPORTS
#define PXIALG_API   __declspec(dllexport)
#else
#define PXIALG_API   __declspec(dllimport)
#endif
#else
#define PXIALG_API
#endif // WIN32

#ifdef __cplusplus
extern "C"
{
#endif
PXIALG_API int HHRVReset(void);
PXIALG_API int HHRVGetMemorySize(int enable_lhr, int test_seconds, int sampling_rate);
PXIALG_API int HHRVOpen(void *p_buffer);
PXIALG_API int HHRVProcess(int data_ready, float data, float time);
PXIALG_API int HHRVClose(void);

PXIALG_API int HHRVGetVersion(void);
PXIALG_API float HHRVGetSDNN(void);
PXIALG_API int HHRVGetSDNNLevel(int m_iAge, float dSDNN);
PXIALG_API float HHRVGetLHRatio(float *nlf, float *nhf);
PXIALG_API float HHRVGetRMSSD(void);
PXIALG_API int HHRVGetSleepQuality(int age);
PXIALG_API int HHRVGetOnlineRRIReportFlag(void);
PXIALG_API float HHRVGetOnlineRRI(void);
PXIALG_API int HHRVGetOnlineRRIConfidenceLevel(void);
PXIALG_API float HHRVGetOnlineRRITimePoint(void);
PXIALG_API int HHRVGetRRINum(void);
PXIALG_API float *HHRVGetRRIBuf(void);
PXIALG_API float HHRVGetNoiseRate(void);
PXIALG_API float HHRVGetRRIStability(void);
PXIALG_API float HHRVGetRRIQuality(void);
PXIALG_API int HHRVGetReadyFlag(void);
PXIALG_API int HHRVGetHRAvg(void);

/*PXIALG_API void HRVSetFreqOffset(float FreqOffset); */
/*PXIALG_API void HRVSetDiffTime(float DiffTime, int SampleNum); */
#ifdef __cplusplus
}
#endif

#endif /* _PXIALG_HRV_v3_ */
