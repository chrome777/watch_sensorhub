/* algorithm */
#include "pxialg_hrv.h"
/* testpattern */
#include "pah815x_testpattern_HRV.h"

/* C language */
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include "pah_815x_config.h"
#include "pah_815x_comm.h"

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

#define        TOTAL_CHANNEL              2
#define        HRV_ENABLE_LHR_TEST             1
#define        HRV_SAMPLING_RATE_TEST          20
#define        HRV_COLLECTION_SECONDS_TEST     180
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

    version = HRVGetVersion();
    LOG_PRINT("version =%d \n", version);

    buffer_size = HRVGetMemorySize(HRV_ENABLE_LHR_TEST, HRV_COLLECTION_SECONDS_TEST, HRV_SAMPLING_RATE_TEST);
    LOG_PRINT("buffer_size = %d  \n", buffer_size);

    if (!buffer_size) {
        LOG_PRINT("HRVGetMemorySize(), failed to get memory size \n");
        return;
    }

    pBuffer = malloc(buffer_size);
    if (!pBuffer) {
        return;
    }

    sensor_delay_ms(50);
    if (!HRVOpen(pBuffer)) {
        LOG_PRINT("HRVOpen() failed. \n");
        free(pBuffer);
        return;
    }

    LOG_PRINT("ARRAY_SIZE = %d\n", array_szie(PAH815x_rawdata_HRV));
    sensor_delay_ms(50);

    for (i = 0; i < (array_szie(PAH815x_rawdata_HRV)); i++) {

        float duration_new = (float)duration_HRV[i];
        int ppg_count_per_ch = PAH815x_rawdata_HRV[i][1];
        float timeInterval = duration_new / (ppg_count_per_ch / NF_PPG_CHANNEL);
        int HR_out = 0;
        LOG_PRINT("timeInterval = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(timeInterval));
        /*log_printf("   ppg_num = %d  ",ppg_count_per_ch); */
        sensor_delay_ms(50);
        /*NRF_LOG_FLUSH(); */

        for (j = 0; j < (ppg_count_per_ch / NF_PPG_CHANNEL); j++) {
#if NF_PPG_CHANNEL == 1
            int green1 = PAH815x_rawdata_HRV[i][j + 1];

            float raw_data = (float)green1;
#else
            int green1 = PAH815x_rawdata_HRV[i][NF_PPG_CHANNEL * j + 2];

            int green2 = PAH815x_rawdata_HRV[i][NF_PPG_CHANNEL * j + 3];

            float raw_data = (float)green1 + (float)green2;

#endif

            HRVSetDiffTime(timeInterval, 1);
            HRVProcess(1, raw_data);
            duration_total += timeInterval;

            /*nrf_delay_ms(50); */
            if ((duration_total > 25000) && (!HRVGetReadyFlag())) {
                LOG_PRINT("PPG Raw data is too Weak\r\n");
                LOG_PRINT("TEST Stop\r\n");
                sensor_delay_ms(50);
                /*NRF_LOG_FLUSH(); */
                return;
            }
            if (SDNN_ReadyFlag == 1 || HRVGetReadyFlag()) {
                /*if (HRVGetReadyFlag()) */
                SDNN_ReadyFlag = 1;
                collect_duration += timeInterval;

                if (collect_duration > (HRV_COLLECTION_SECONDS_TEST * 1000)) {
                    LOG_PRINT("  collect_duration = "LOG_FLOAT_MARKER " \n", LOG_FLOAT(collect_duration));
                    LOG_PRINT("\n");
                    float RMSSD = 0;
                    float SDNN = 0;
                    int HRAvg = 0;
                    int Anomaly_Flag = 0;
                    uint32_t qq1 = (uint32_t)sensor_get_ms();
                    HRAvg = HRVGetHRAvg();
                    uint32_t qq2 = (uint32_t)sensor_get_ms();
                    RMSSD = HRVGetRMSSD();
                    uint32_t qq3 = (uint32_t)sensor_get_ms();
                    SDNN = HRVGetSDNN();
                    uint32_t qq4 = (uint32_t)sensor_get_ms();
                    float tt = HRVGetRRIQuality();
                    uint32_t qq5 = (uint32_t)sensor_get_ms();
                    Anomaly_Flag = HRVGetAnomalyFlag();
                    uint32_t qq6 = (uint32_t)sensor_get_ms();
                    LOG_PRINT("HRAvg = %d  SDNN = "LOG_FLOAT_MARKER "  HRV_Quality = "LOG_FLOAT_MARKER "  Anomaly_Flag= %d \n", HRAvg, LOG_FLOAT(SDNN), LOG_FLOAT(tt), Anomaly_Flag);
                    LOG_PRINT("RMSSD = "LOG_FLOAT_MARKER "\n", LOG_FLOAT(RMSSD));
                    LOG_PRINT("CAL_TIME_HRV_TEST= %d,%d,%d,%d,%d,\n", qq2 - qq1, qq3 - qq2, qq4 - qq3, qq5 - qq4, qq6 - qq5);

                    sensor_delay_ms(50);
                    /*NRF_LOG_FLUSH(); */

                    if (tt > 0.4f) {
                        LOG_PRINT("HRV_Quality Good\n");
                        /*NRF_LOG_FLUSH(); */
                    }
                    else {
                        LOG_PRINT("HRV_Quality Weak\n");
                        /*NRF_LOG_FLUSH(); */
                    }
                    /*NRF_LOG_FLUSH(); */
                    HRVClose();
                    return;
                }
            }
        }

        HR_out = HRVGetHRAvg();
        LOG_PRINT("total_duration = "LOG_FLOAT_MARKER " ", LOG_FLOAT(duration_total));
        LOG_PRINT("  Ready = %d  ", HRVGetReadyFlag());
        LOG_PRINT("  collect_duration = "LOG_FLOAT_MARKER " ", LOG_FLOAT(collect_duration));
        LOG_PRINT("  HR_out = %d \n", HR_out);

        /*} */
    }
    /*NRF_LOG_FLUSH(); */
    free(pBuffer);
    return;
}
