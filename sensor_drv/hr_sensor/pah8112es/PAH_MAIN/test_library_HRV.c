/* algorithm */
#include "pxialg_hrv.h"
/* testpattern */
#include "pah8112_testpattern_HRV.h"
/* platform */
#include <stdlib.h>
#include "pah_comm.h"
#include <math.h>

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

#define        TOTAL_CHANNEL              1
#define        HRV_ENABLE_LHR             1
#define        HRV_SAMPLING_RATE          20
#define        HRV_COLLECTION_SECONDS     180
static float duration_total = 0.0f;
static float collect_duration = 0.0f;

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

void test_library_HRV(void)
{
    int i = 0;
    int j = 0;
    int32_t version = 0;

    int buffer_size = 0;
    void *pBuffer = NULL;
    /*int     time_s,time_e,time_c; */
    int SDNN_ReadyFlag = 0;

    /*NRF_LOG_FLUSH(); */

    version = HRVGetVersion();
    printf("version =%d \n", version);

    buffer_size = HRVGetMemorySize(HRV_ENABLE_LHR, HRV_COLLECTION_SECONDS, HRV_SAMPLING_RATE);
    printf("buffer_size = %d  \n", buffer_size);
    if (!buffer_size) {
        printf("HRVGetMemorySize(), failed to get memory size \n");
        return;
    }

    pBuffer = malloc(buffer_size);
    if (!pBuffer) {
        return;
    }
    sensor_delay_ms(50);
    if (!HRVOpen(pBuffer)) {
        printf("HRVOpen() failed. \n");
        free(pBuffer);
        return;
    }

    printf("ARRAY_SIZE = %d\n", array_szie(PAH8112_rawdata_HRV));
/******************************************************************* */
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    for (i = 0; i < (array_szie(PAH8112_rawdata_HRV)); i++) {
        if (TOTAL_CHANNEL == 1) {
            float duration_new = (float)duration_HRV[i];
            int ppg_count_per_ch = PAH8112_rawdata_HRV[i][0];
            float timeInterval = duration_new / ppg_count_per_ch;

            printf("timeInterval = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(timeInterval));
            /*printf("   ppg_num = %d  ",ppg_count_per_ch); */
            sensor_delay_ms(50);
            /*NRF_LOG_FLUSH(); */

            for (j = 0; j < ppg_count_per_ch; j++) {
                int green1 = PAH8112_rawdata_HRV[i][j + 1];
                /* printf("  %d  ",green1); */

                float raw_data = (float)green1;
                HRVSetDiffTime(timeInterval, 1);
                HRVProcess(1, raw_data);
                duration_total += timeInterval;

                /*sensor_delay_ms(50); */
                if ((duration_total > 25000) && (!HRVGetReadyFlag())) {
                    printf("PPG Raw data is too Weak\r\n");
                    printf("TEST Stop\r\n");
                    sensor_delay_ms(50);
                    /*NRF_LOG_FLUSH(); */
                    return;
                }
                if (SDNN_ReadyFlag == 1 || HRVGetReadyFlag()) {
                    /*if (HRVGetReadyFlag()) */
                    SDNN_ReadyFlag = 1;
                    collect_duration += timeInterval;

                    if (collect_duration > (HRV_COLLECTION_SECONDS * 1000)) {
                        printf("  collect_duration = "LOG_FLOAT_MARKER " \n", LOG_FLOAT(collect_duration));
                        printf("\n");
                        float RMSSD = 0;
                        float SDNN = 0;
                        int HRAvg = 0;
                        int Anomaly_Flag = 0;
                        HRAvg = HRVGetHRAvg();
                        RMSSD = HRVGetRMSSD();
                        SDNN = HRVGetSDNN();
                        float tt = HRVGetRRIQuality();
                        Anomaly_Flag = HRVGetAnomalyFlag();
                        printf("HRAvg = %d  SDNN = "LOG_FLOAT_MARKER "  HRV_Quality = "LOG_FLOAT_MARKER "  Anomaly_Flag= %d \n", HRAvg, LOG_FLOAT(SDNN), LOG_FLOAT(tt), Anomaly_Flag);
                        printf("RMSSD = "LOG_FLOAT_MARKER "\n", LOG_FLOAT(RMSSD));

                        sensor_delay_ms(100);
                        /*NRF_LOG_FLUSH(); */

                        if (tt > 0.4f) {
                            printf("HRV_Quality Good\n");
                            /*NRF_LOG_FLUSH(); */
                        }
                        else {
                            printf("HRV_Quality Weak\n");
                            /*NRF_LOG_FLUSH(); */
                        }
                        /*NRF_LOG_FLUSH(); */
                        HRVClose();
                        return;
                    }
                }
            }

            printf("total_duration = "LOG_FLOAT_MARKER " ", LOG_FLOAT(duration_total));
            printf("  Ready = %d  ", HRVGetReadyFlag());
            printf("  collect_duration = "LOG_FLOAT_MARKER " \n", LOG_FLOAT(collect_duration));
            /*HRVClose_IHB(); */
        }
    }
    /*NRF_LOG_FLUSH(); */
    free(pBuffer);
    return;
}
