/* algorithm */
#include "pxialg_spo2.h"
/* HR algorithm */
#include "pxialg.h"
/* testpattern */
#include "pah8112_testpattern_SPO2.h"
/* platform */
#include <stdlib.h>
#include "pah_comm.h"
#include <math.h>

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

#define SAMPLES_PER_CHANNEL 25
#define TOTAL_CHANNEL 3

/*#define Open_Rest_Flow */
/*============================================================================ */
/* PUBLIC FUNCTION DEFINITIONS */
/*============================================================================ */
/*#define LOG_FLOAT_MARKER "%d.%03d" */

/**
 * @brief Macro for dissecting a float number into two numbers (integer and residuum).
 */
/*#define LOG_FLOAT(val) (int32_t)(val),                                     \
   //                       (int32_t)(((val > 0) ? (val) - (int32_t)(val)       \
   //                       : (int32_t)(val) - (val))*1000) */

static SpO2_mems_t mems_data_raw[150];         /*add item */

typedef struct {
    void *pBuffer;
    void *hr_pBuffer;
} pxialg_spo2_state;

void test_library_SPO2(void)
{
    int i = 0;
    int j = 0;
    int32_t version = 0;
    float mySpO2 = 0;
    uint8_t ReadyFlag = 0;
    int buffer_size = 0;
    void *pBuffer = NULL;

    static uint32_t count_time = 0;                 /*add item for V560 */
    uint32_t effective = 0;                         /*add item for V560 */
    float FirstSpO2 = 0.0f;
    uint8_t first_falg = 0;
    uint8_t reset_flag = 0;                         /* add item for Flow */
    uint8_t over_mems_flag = 0;                     /* add item for Flow */
    uint8_t time_out_flag = 0;                      /* add item for Flow */

    /*int     time_s,time_e,time_c; */
    static pxialg_spo2_state _spo2_state;
    pah8series_data_t pxialg_data;

    version = SpO2_Version();
    printf("SPO2_version =%d \n", version);
    buffer_size = SpO2_OpenSize();
    printf("SPO2_size = %d  \n", buffer_size);
    pBuffer = malloc(buffer_size);

    sensor_delay_ms(50);
    if (!pBuffer) {
        printf("Out of memory. \n");
        return;
    }
    sensor_delay_ms(50);
    if (SpO2_Open(pBuffer) != SPO2_MSG_SUCCESS) {
        printf("SpO2_Open() failed. \n");
        free(pBuffer);
        return;
    }
    /*printf("pBuffer =%x \n",pBuffer); */
    SpO2_SetInputRatioHighBound(93.0f);
    SpO2_SetInputRatioLowBound(87.0f);
    SpO2_SetInputModelScale(0.5f);

    SpO2_SetMotionDetectionLevel(2.0);

    SpO2_SetInputCoefHigh0(-37118.40625f);
    SpO2_SetInputCoefHigh1(1146.76513671875f);
    SpO2_SetInputCoefHigh2(-11.7852153778076f);
    SpO2_SetInputCoefHigh3(0.0403929986059666f);

    SpO2_SetInputCoefMid0(-840.949523925781f);
    SpO2_SetInputCoefMid1(30.6027145385742f);
    SpO2_SetInputCoefMid2(-0.352486997842789f);
    SpO2_SetInputCoefMid3(0.00141100003384054f);

    SpO2_SetInputCoefLow0(-20.6128444671631f);
    SpO2_SetInputCoefLow1(2.0620698928833f);
    SpO2_SetInputCoefLow2(-0.0210389997810125f);
    SpO2_SetInputCoefLow3(0.00012599999899976f);

    SpO2_SetIIRFilterRatio(0.5f);
    SpO2_SetInputCorrelationTh(0.949999988079071);
    SpO2_SetInputRatioLow(0.0500000007450581f);

    SpO2_SetInputFlagCheckHr(1);
    SpO2_Set_Update_Sec(1.0);
    SpO2_Set_Init_Low_SpO2_Constrain(0.0);

    SpO2_SetOutputHighBound(100.0f);
    SpO2_SetOutputLowBound(60.0f);

    SpO2_Set_Keep_Init_SpO2_Bound(94.80f);
    SpO2_Set_Keep_Init_SpO2_Count_Th(60.0f);
    SpO2_Set_SpO2_Bias_Value(0.5f);
    SpO2_Set_SpO2_Outlier_Smooth_Coef(5.5f);
    SpO2_Set_SpO2_Decrease_Coef(0.5f);
    SpO2_SetSkipDataLen(0);

    /*/ static  Hr */
    version = PxiAlg_Version();
    printf("HR_Version = %d \r\n", version);

    uint32_t Query_Mem_Size = PxiAlg_Query_Mem_Size();
    printf("HR_Mem_Size = %d \r\n", Query_Mem_Size);

    _spo2_state.hr_pBuffer = malloc(Query_Mem_Size);

    PxiAlg_Open_Mem(_spo2_state.hr_pBuffer);

    /*V114009 parameter defeine */
    PxiAlg_SetQualityThreshold(0.35f);
    PxiAlg_SetHRSmoothWeight(0.9f);
    PxiAlg_SetProcWindow(5.0f, 5.0f);
    PxiAlg_SetTimeoutLength(30.0f);
    /*PxiAlg_SetMemsScale(1);		      //MEMS 2/4/8/16G : 0/1/2/3 */
    PxiAlg_SetSkipSampleNum(10);
    PxiAlg_SetMemsScaleBase(1, 0);      /*MEMS 2/4/8/16G : 0/1/2/3 */
    PxiAlg_SetForceOutputLink(10, 90, 60, 1, 0.9f);
    PxiAlg_SetNormalOutput(200, 40, 1);
    PxiAlg_SetForceRipple(3, 1);
    /*PxiAlg_SetForceOutput(30, 120, 45); */
    /*PxiAlg_SetForceOutputTime(10); */
    PxiAlg_SetPackage(0, 1);

/*-----------------------------------------------// */
    /*int32_t  index_count=0; */
    int32_t alg_count = 0;
    /*int32_t  data_buf_count = 0 ; */
    /*int32_t  meme_buf_count = 0 ; */
    int32_t mems_index_count = 0;
    /*int32_t  data_buf_time = 0 ; */
    /*uint32_t ppg_time  = 0 ; */
    printf("ARRAY_SIZE = %d\n", array_szie(PAH8112_rawdata_SPO2));
/******************************************************************* */
    float correlation = 0.0f;
    float trust_flag = 0.0f;
    float MEMS_RMS = 0.0f;
    float myHR = 0.0f;
    int ret_value = 0;
    float hr_grader = 0.0f;
    uint8_t ready_flag = 0;
/******************************************************************** */

    sensor_delay_ms(50);

    for (i = 0; i < array_szie(PAH8112_rawdata_SPO2); i++) {

        uint32_t touch_flag = PAH8112_rawdata_SPO2[i][0];
        uint32_t time = duration_SPO2[i];
        int ppg_count_per_ch = PAH8112_rawdata_SPO2[i][1];
        int frame_number = frame_SPO2[i];
        int mems_number = PAH8112_mems_SPO2[i][0];
        int32_t RAW_DATA[40] = { 0 };

        for (j = 0; j < ppg_count_per_ch; j++) {
            RAW_DATA[j] = PAH8112_rawdata_SPO2[i][j + 2];
            /*printf("RAW_DATA = %d\n", RAW_DATA[j]); */
        }

        for (j = 0; j < (PAH8112_mems_SPO2[i][0]); j++) {
            mems_data_raw[j].data[0] = PAH8112_mems_SPO2[i][3 * j + 1];
            mems_data_raw[j].data[1] = PAH8112_mems_SPO2[i][3 * j + 2];
            mems_data_raw[j].data[2] = PAH8112_mems_SPO2[i][3 * j + 3];
        }

        sensor_delay_ms(40);
        pxialg_data.touch_flag = touch_flag;
        pxialg_data.time = time;
        pxialg_data.ppg_data = (int32_t *)RAW_DATA;
        pxialg_data.nf_ppg_channel = NF_PPG_CHANNEL;
        pxialg_data.nf_ppg_per_channel = ppg_count_per_ch / NF_PPG_CHANNEL;
        pxialg_data.frame_count = frame_number;
        pxialg_data.nf_mems = mems_number;
        pxialg_data.mems_data = (int16_t *)mems_data_raw;

        ret_value = PxiAlg_Entrance(&pxialg_data);

        alg_count = alg_count + PAH8112_rawdata_SPO2[i][1] / NF_PPG_CHANNEL;
        sensor_delay_ms(40);

        /*if( ret_value == FLAG_DATA_READY) */
        if (PxiAlg_GetHrUpdateFlag()) {
            PxiAlg_HrGet(&myHR);
            ready_flag = PxiAlg_GetReadyFlag();
            PxiAlg_GetSigGrade(&hr_grader);
/*					   printf("myHR = "LOG_FLOAT_MARKER" ",LOG_FLOAT(myHR)); */
/*						 sensor_delay_ms(100); */
/*             //printf("myHR_opt = "LOG_FLOAT_MARKER" ",LOG_FLOAT(myHR_opt)); */
/*						 printf("grade = "LOG_FLOAT_MARKER"\n ",LOG_FLOAT(hr_grader)); */
/*					   sensor_delay_ms(100); */
        }
        /*ready_flag = PxiAlg_GetReadyFlag(); */
        /*PxiAlg_GetSigGrade(&hr_grader); */

        sensor_delay_ms(50);
        SpO2_SetHrValue(myHR);
        SpO2_SetMems(mems_data_raw, pxialg_data.nf_mems);
        ret_value = SpO2_Process(1, NF_PPG_CHANNEL, pxialg_data.ppg_data, pxialg_data.nf_ppg_per_channel, pxialg_data.time);
        SpO2_GetSpO2(&mySpO2);
        SpO2_GetReadyFlag(&ReadyFlag);
        SpO2_info_t _spo2_detect_item;
        SpO2_GetInfo(&_spo2_detect_item);
        correlation = _spo2_detect_item.Noise;
        trust_flag = _spo2_detect_item.Output[3];
        MEMS_RMS = _spo2_detect_item.RMS;

        sensor_delay_ms(50);
        if (ret_value == 0 && (alg_count >= 25)) {
            alg_count = alg_count - 25;
            if (ReadyFlag > 0) {
                printf("Ready = %d,", ReadyFlag);
                sensor_delay_ms(50);
                printf("myHR = "LOG_FLOAT_MARKER " ", LOG_FLOAT(myHR));
                /*printf("myHR_opt = "LOG_FLOAT_MARKER" ",LOG_FLOAT(myHR_opt)); */
                sensor_delay_ms(50);
                printf("grade = "LOG_FLOAT_MARKER " ", LOG_FLOAT(hr_grader));
                sensor_delay_ms(50);
                printf(",mySpO2 = "LOG_FLOAT_MARKER " ", LOG_FLOAT(mySpO2));
                sensor_delay_ms(50);
                printf(",trust_flag = "LOG_FLOAT_MARKER " ", LOG_FLOAT(trust_flag));
                sensor_delay_ms(50);
                printf(",MEMS_RMS    = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(MEMS_RMS));
                /*printf("  ,count_time = %d ", count_time); */
            }
            else {
                printf("Ready = %d,", ReadyFlag);
                sensor_delay_ms(50);
                printf("myHR = "LOG_FLOAT_MARKER " ", LOG_FLOAT(myHR));
                sensor_delay_ms(50);
                /*printf("myHR_opt = "LOG_FLOAT_MARKER" ",LOG_FLOAT(myHR_opt)); */
                printf("grade = "LOG_FLOAT_MARKER " ", LOG_FLOAT(hr_grader));
                sensor_delay_ms(50);
                printf(",mySpO2 = "LOG_FLOAT_MARKER " ", LOG_FLOAT(mySpO2));
                sensor_delay_ms(80);
                printf(",trust_flag = "LOG_FLOAT_MARKER " ", LOG_FLOAT(trust_flag));
                sensor_delay_ms(50);
                printf(",MEMS_RMS    = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(MEMS_RMS));
                /*printf("  ,count_time : % d ", count_time); */
            }

            float new_spo2 = mySpO2;
            count_time++;
#if defined(Optimize_SPO2_flow)
            if (new_spo2 > 0) {
                if (first_falg == 0) {
                    FirstSpO2 = new_spo2;
                    first_falg = 1;
                }
                if (FirstSpO2 >= 90) {
                    if (effective < 3) {
                        /*n+=1; */
                        if (trust_flag == 1 && MEMS_RMS <= MEMS_RMS_MAX_TH) {
                            effective += 1;
                            /*printf("  ,Opt_SPO2    = "LOG_FLOAT_MARKER"  ",LOG_FLOAT(new_spo2)); */
                        }
                        else {
                            if (MEMS_RMS >= MEMS_RMS_MAX_BREAK_TH) {                        /*&& new_spo2>0) */
                                over_mems_flag = 1;
                                printf("  over_mems_flag = %d,", over_mems_flag);
                                printf("  Detect serious motion please stop meassurment ");
                            }
                            else {
                                /*printf("  ,Opt_SPO2    = "LOG_FLOAT_MARKER"  ",LOG_FLOAT(new_spo2)); */
                            }
                        }
                    }
                    else {

                        if (trust_flag == 1 && MEMS_RMS <= MEMS_RMS_MAX_TH) {
                            effective += 1;
                            printf("  ,Opt_SPO2    = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(new_spo2));
                        }
                        else {
                            if (MEMS_RMS >= MEMS_RMS_MAX_BREAK_TH) {
                                over_mems_flag = 1;
                                printf("  over_mems_flag = %d,", over_mems_flag);
                                printf("  Detect serious motion please stop meassurment ");
                            }
                            else {
                                printf("  ,Opt_SPO2    = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(new_spo2));
                            }
                        }
                    }

                    if (count_time >= 60 && effective < 3) {
                        time_out_flag = 1;
                        printf("  timeout_flag = %d,", time_out_flag);
                        printf("  No_effective_value_stop_measurement_spo2 ");
                    }
                    printf("\n");
                }
                else {
                    if (effective < 5) {
                        /*n+=1; */
                        if (trust_flag == 1 && MEMS_RMS <= MEMS_RMS_MAX_TH) {
                            effective += 1;
                        }
                        else {
                            if (MEMS_RMS >= MEMS_RMS_MAX_BREAK_TH) {                        /*&& new_spo2>0) */
                                over_mems_flag = 1;
                                printf("  over_mems_flag = %d,", over_mems_flag);
                                printf("  Detect serious motion please stop meassurment ");
                            }
                        }
                    }
                    else {

                        if (trust_flag == 1 && MEMS_RMS <= MEMS_RMS_MAX_TH) {
                            effective += 1;
                            printf("  ,Opt_SPO2    = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(new_spo2));
                        }
                        else {
                            if (MEMS_RMS >= MEMS_RMS_MAX_BREAK_TH) {
                                over_mems_flag = 1;
                                printf("  over_mems_flag = %d,", over_mems_flag);
                                printf("  Detect serious motion please stop meassurment ");
                            }
                            else {
                                printf("  ,Opt_SPO2    = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(new_spo2));
                            }
                        }
                    }

                    if (count_time >= 60 && effective < 5) {
                        time_out_flag = 1;
                        printf("  timeout_flag = %d,", time_out_flag);
                        printf("  No_effective_value_stop_measurement_spo2 ");
                    }

                    if (reset_flag == 0 && new_spo2 >= 90) {
                        reset_flag = 1;
                        effective = 0;
                        printf("  reset_flag = %d,", reset_flag);
                        printf("  Detect_ascending_rest_flow ");
                    }

                    printf("\n");
                }
            }
            else {
                if (MEMS_RMS >= MEMS_RMS_MAX_BREAK_TH) {
                    over_mems_flag = 1;
                    printf("  over_mems_flag = %d,", over_mems_flag);
                    printf("  Before_get_spo2_Detect serious motion please stop meassurment ");
                }

                if (count_time >= 60) {
                    time_out_flag = 1;
                    printf("  timeout_flag = %d,", time_out_flag);
                    printf("  No_SpO2_value_stop_measurement ");
                }
                printf("\n");
            }

#endif
        }
        else {

            switch (ret_value) {
                case SPO2_MSG_ALG_NOT_OPEN:
                    printf("Algorithm is not initialized. \n");
                    break;

                case SPO2_MSG_ALG_REOPEN:
                    printf("Algorithm is re initialized. \n");
                    break;

                case SPO2_MSG_ALG_NOT_SUPPORT:
                    printf("Algorithm is not support. \n");
                    break;

                default:
                    printf("Algorithm unhandle error = %d \n", ret_value);
                    break;
            }
        }

        /*NRF_LOG_FLUSH(); */
        sensor_delay_ms(40);
    }

    printf("Out of memory. \n");
    sensor_delay_ms(10);
    SpO2_Close();

    free(pBuffer);

    return;
}
