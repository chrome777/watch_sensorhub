/* algorithm */
#include "pxialg_rr_v30x.h"
/* testpattern */
#include "pah815x_testpattern_RR_2.h"
/* C language */
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include "pah_815x_comm.h"

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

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

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))
#define TOTAL_CHANNEL 3

#define        RRI_ENABLE_LHR               0
#define        RR_ENABLE                    1
#define        RR_SAMPLING_RATE             25  /*100 */
#define        RR_COLLECTION_SECONDS        60  /*180 */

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
typedef struct {
    void *pBuffer;
    float collect_duration;
    uint8_t has_got_sdnn;
} rr_state_s;
#if 1
void test_library_RR_2(void)
{
    int i = 0;
    int j = 0;
    /*int32_t version       = 0     ; */
    int buffer_size = 0;
    /*int     time_s,time_e,time_c; */
    float rri = 0.0f;
    float rri_time_point = 0.0f;
    int rri_confidence = 0;
    int rr = 0;
    float mems_flag = 0;

    int ppg_sample_num = 0;
    int mems_number = 0;
    uint32_t ppg_ch_num = NF_PPG_CHANNEL;
    int32_t Green = 0;
    int32_t touch_flag = 0;

    uint32_t duration = 0;
    float mems_time = 0;
    float ppg_time = 0;

    rr_state_s _state;

    buffer_size = RESPGetMemorySize(RRI_ENABLE_LHR, RR_ENABLE, RR_COLLECTION_SECONDS, RR_SAMPLING_RATE);
    LOG_PRINT("RR_buffer_size = %d  \n", buffer_size);
    LOG_PRINT("RR_Version = %d size = %d \n", RESPGetVersion(), buffer_size);

    _state.pBuffer = (void *)malloc(buffer_size);

    RESPOpen(_state.pBuffer);
    HHRVSetRRIQualityMode(1);
    sensor_delay_ms(50);
    if (!buffer_size) {
        LOG_PRINT("RRVGetMemorySize(), failed to get memory size \n");
        return;
    }
    sensor_delay_ms(50);

    LOG_PRINT("ARRAY_SIZE = %d\n", array_szie(PAH815x_rawdata_RR));
/******************************************************************* */
    sensor_delay_ms(50);

    for (i = 0; i < (array_szie(PAH815x_rawdata_RR)); i++) {
        ppg_sample_num = PAH815x_rawdata_RR[i][1] / ppg_ch_num;
        ppg_time = duration / ppg_sample_num;
        touch_flag = PAH815x_rawdata_RR[i][0];
        duration = duration_RR[i];
        mems_number = PAH815x_mems_RR[i][0];
        mems_time = (float)duration / mems_number;

        /*LOG_PRINT("ppg_sample_num = %d,ppg_time =%f\n",ppg_sample_num,ppg_time); */
        float Mems_data_buf[3] = { 0 };
        /*LOG_PRINT("mems_time = %f\n",mems_time); */
        for (j = 0; j < mems_number; j++) {
            Mems_data_buf[0] = PAH815x_mems_RR[i][3 * j + 1];
            Mems_data_buf[1] = PAH815x_mems_RR[i][3 * j + 2];
            Mems_data_buf[2] = PAH815x_mems_RR[i][3 * j + 3];
            HHRVProcessM(1, Mems_data_buf, mems_time);
        }

        for (j = 0; j < ppg_sample_num; ++j) {
            Green = PAH815x_rawdata_RR[i][2 + ppg_ch_num * j];
            /*LOG_PRINT("Green =%d\n",Green); */
            float raw_data = (float)Green;

            RESPProcess(touch_flag, raw_data, (float)duration / ppg_sample_num);

            if (HHRVGetOnlineRRIReportFlag() == 1) {
                rri = HHRVGetOnlineRRI();

                rri_time_point = HHRVGetOnlineRRITimePoint();
                rri_confidence = HHRVGetOnlineRRIConfidenceLevel();
                rr = RESPGetRR();
                mems_flag = HHRVGetMEMSwgs(5);

                LOG_PRINT("rri = %d,  rri_confidence_level= %d,  rri_time_point = %d, rr= %d,  mems = %d  \n", (int)rri, rri_confidence, (int)rri_time_point, rr, (int)mems_flag);
            }
        }
    }

    free(_state.pBuffer);
    return;
}

#endif
