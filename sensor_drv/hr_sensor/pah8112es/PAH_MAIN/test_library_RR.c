/* algorithm */
#include "pxialg_rr.h"
/* testpattern */
#include "pah8112_testpattern_RR.h"
/* platform */
#include <stdlib.h>
#include "pah_comm.h"
#include <math.h>

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))
#define TOTAL_CHANNEL 3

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

void test_library_RR(void)
{
    int i = 0;
    int j = 0;
    /*int32_t version       = 0     ; */

    int buffer_size = 0;
    void *pBuffer = NULL;
    /*int     time_s,time_e,time_c; */
    int RR = 0;
    float Reliability = 0;
    int before_RR = 0;
    float before_Reliability = 0;

    typedef struct {
        void *pBuffer;
        float collect_duration;
        uint8_t has_got_sdnn;
    } rr_state_s;

    rr_state_s _state;

    /*NRF_LOG_FLUSH(); */

    buffer_size = RR8002_Memory_Size();
    printf("RR8002_Version = %d size = %d \n", RR8002_Version(), buffer_size);

    /*pBuffer = malloc(buffer_size); */

    _state.pBuffer = (void *)malloc(buffer_size);

    /*RR8002_Open(20, 20); */
    RR8002_Open_Mem(_state.pBuffer, 20, 20);
    sensor_delay_ms(50);
    if (!buffer_size) {
        printf("RRVGetMemorySize(), failed to get memory size \n");
        return;
    }
    sensor_delay_ms(50);
/*     if (!HHRVOpen(pBuffer)) */
/*     { */
/*         printf("Out of memory \n \n"); */
/*          return; */
/*     } */

    printf("ARRAY_SIZE = %d\n", array_szie(PAH8112_rawdata_RR));
/******************************************************************* */
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    for (i = 0; i < (array_szie(PAH8112_rawdata_RR)); i++) {
        if (TOTAL_CHANNEL == 3) {
            int ppg_count_per_ch = PAH8112_rawdata_RR[i][0];
            int nf_mems = PAH8112_mems_RR[i][0];
            /*printf("ppg_count_per_ch = %d  ",ppg_count_per_ch); */
            /*printf("nf_mems = %d  ",nf_mems); */

            float Mems_data_buf[3 * 33];
            float RAW_DATA_CH1[20];         /* Green */
            float RAW_DATA_CH2[20];         /* Red */
            float RAW_DATA_IR0[20];         /* IR */

            sensor_delay_ms(50);
            /*NRF_LOG_FLUSH(); */

            for (j = 0; j < ppg_count_per_ch / 2; j++) {
                /*float green1 = (float)PAH8112_rawdata_RR[i][3*j+1]; */
                float ir1 = (float)PAH8112_rawdata_RR[i][2 * j + 1];
                float red1 = (float)PAH8112_rawdata_RR[i][2 * j + 2];
                /*uint32_t ir1     = PAH8112_rawdata_RR[i][2*j+1]; */
                /*uint32_t red1    = PAH8112_rawdata_RR[i][2*j+2]; */
                RAW_DATA_CH1[j] = red1;
                RAW_DATA_CH2[j] = ir1;
                RAW_DATA_IR0[j] = 0;
                /*printf("RAW_DATA_CH1 %d\n",green1); */
                /*printf("RAW_DATA_CH2 %d\n",ir1); */
            }
            /*printf("\n"); */

            for (j = 0; j < (PAH8112_mems_RR[i][0]); j++) {
                Mems_data_buf[j * 3] = (float)PAH8112_mems_RR[i][j * 3 + 1];
                Mems_data_buf[j * 3 + 1] = (float)PAH8112_mems_RR[i][j * 3 + 2];
                Mems_data_buf[j * 3 + 2] = (float)PAH8112_mems_RR[i][j * 3 + 3];
            }

            RR8002_Process(RAW_DATA_CH1, RAW_DATA_CH2, RAW_DATA_IR0, Mems_data_buf, &RR, &Reliability, ppg_count_per_ch / 2, nf_mems, _state.pBuffer);

            if (Reliability != 0) {
                printf("RR = %d  Reliability = "LOG_FLOAT_MARKER " \n", RR, LOG_FLOAT(Reliability));
                before_RR = RR;
                before_Reliability = Reliability;
            }
            else {
                printf("RR = %d  Reliability = "LOG_FLOAT_MARKER " \n", before_RR, LOG_FLOAT(before_Reliability));
            }
        }
    }

    /*NRF_LOG_FLUSH(); */
    free(pBuffer);
    return;
}
