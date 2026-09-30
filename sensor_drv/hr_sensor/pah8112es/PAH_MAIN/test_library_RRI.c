/* algorithm */
#include "pxialg_hrv_v3.h"
/* testpattern */
#include "pah8112_testpattern_RRI.h"
/* platform */
#include <stdlib.h>
#include "pah_comm.h"
#include <math.h>

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

#define        TOTAL_CHANNEL                1
#define        RRI_ENABLE_LHR               1
#define        RRI_SAMPLING_RATE            100
#define        RRI_COLLECTION_SECONDS       0

/*============================================================================ */
/* PUBLIC FUNCTION DEFINITIONS */
/*============================================================================ */
/*#define LOG_FLOAT_MARKER "%d.%03d" */

/**
 * @brief Macro for dissecting a float number into two numbers (integer and residuum).
 */
/*#define LOG_FLOAT(val) (int32_t)(val),                                     \
                          (int32_t)(((val > 0) ? (val) - (int32_t)(val)       \
                          : (int32_t)(val) - (val))*1000) */

void test_library_RRI(void)
{
    int i = 0;
    int j = 0;
    int32_t version = 0;

    int buffer_size = 0;
    void *pBuffer = NULL;
    /*int     time_s,time_e,time_c; */
    float rri = 0.0f;
    float rri_time_point = 0.0f;
    int rri_confidence = 0;

    /*NRF_LOG_FLUSH(); */

    version = HHRVGetVersion();
    printf("version =%d \n", version);

    buffer_size = HHRVGetMemorySize(RRI_ENABLE_LHR, RRI_COLLECTION_SECONDS, RRI_SAMPLING_RATE);
    printf("buffer_size = %d  \n", buffer_size);
    if (!buffer_size) {
        printf("HHRVGetMemorySize(), failed to get memory size \n");
        return;
    }

    pBuffer = malloc(buffer_size);
    if (!pBuffer) {
        return;
    }

    sensor_delay_ms(50);
    if (!HHRVOpen(pBuffer)) {
        free(pBuffer);
        printf("Out of memory \n \n");
        return;
    }

    printf("ARRAY_SIZE = %d\n", array_szie(PAH8112_rawdata_RRI));
/******************************************************************* */
    /*//NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    for (i = 0; i < (array_szie(PAH8112_rawdata_RRI)); i++) {
        if (TOTAL_CHANNEL == 1) {
            float duration_new = (float)duration_RRI[i];
            int ppg_count_per_ch = PAH8112_rawdata_RRI[i][0];
            float timeInterval = duration_new / ppg_count_per_ch;

            /*printf("timeInterval = "LOG_FLOAT_MARKER"  ",LOG_FLOAT(timeInterval)); */
            /*printf("   ppg_num = %d  ",ppg_count_per_ch); */
            sensor_delay_ms(50);
            /*//NRF_LOG_FLUSH(); */

            for (j = 0; j < ppg_count_per_ch; j++) {
                int green1 = PAH8112_rawdata_RRI[i][j + 1];

                float raw_data = (float)green1;
                HHRVProcess(1, raw_data, timeInterval);
                /*sensor_delay_ms(50); */
                if (HHRVGetOnlineRRIReportFlag() == 1) {
                    rri = HHRVGetOnlineRRI();
                    rri_time_point = HHRVGetOnlineRRITimePoint();
                    rri_confidence = HHRVGetOnlineRRIConfidenceLevel();
                    /*//NRF_LOG_FLUSH(); */
                    printf("rri = %d  rri_confidence_level= %d  rri_time_point = %d \n", (int)rri, rri_confidence, (int)rri_time_point);
                }
            }
            /*printf("  total_duration = "LOG_FLOAT_MARKER" \n",LOG_FLOAT(duration_total)); */
        }
    }
    HHRVClose();
    /*//NRF_LOG_FLUSH(); */
    free(pBuffer);
    return;
}
