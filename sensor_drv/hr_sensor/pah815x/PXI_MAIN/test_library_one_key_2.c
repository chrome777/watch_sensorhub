/* SPO2 algorithm */
#include "pxialg_spo2.h"
/* HR   algorithm */
#include "pxialg.h"
/* HRV algorithm */
#include "pxialg_hrv.h"
/* RR algorithm */
#include "pxialg_rr_v30x.h"

/* test pattern include */
#include "pah815x_testpattern_one_key.h"

/* C language */
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include "pah_815x_main.h"
#include "pah_815x_comm.h"
#include "pxi_nrf_system_clock.h"
#include "pxi_nrf_uart.h"
#include "pxi_nrf_i2c.h"
#include "pxi_nrf_gpio.h"
/* Platform support */
#include "pxi_nrf_debug_print.h"

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

/*#define SAMPLES_PER_CHANNEL 25 */
/*#define TOTAL_CHANNEL 3 */

static SpO2_mems_t mems_data_raw[200];         /*add item */

/*typedef struct */
/*{ */
/*    void *pBuffer; */
/*    void *hr_pBuffer; */
/*} pxialg_spo2_state; */

static void bubblesort(float *input, int count)
{
    int i, j;
    float sort_temp;

    for (i = 0; i < count - 1; i++) {
        for (j = 0; j < count - i - 1; j++) {
            if (input[j + 1] < input[j]) {
                sort_temp = input[j + 1];
                input[j + 1] = input[j];
                input[j] = sort_temp;
            }
        }
    }
}

void test_library_one_key_2(void)
{
    void *pxialg_buffer_spo2 = NULL;
    void *pxialg_buffer_hr = NULL;
    void *pxialg_buffer_hrv = NULL;
    void *pxialg_buffer_rr = NULL;

    static int spo2_version = 0;
    static int hrv_version = 0;
    static int rr_version = 0;
    static int hr_version = 0;

    static uint32_t spo2_buffer_size = 0;
    static uint32_t hrv_buffer_size = 0;
    static uint32_t rr_buffer_size = 0;
    static uint32_t hr_buffer_size = 0;

    /* HRV parameter defiene */
#define HRV_ENABLE_LHR           1
#define HRV_SAMPLING_RATE        25
#define HRV_COLLECTION_SECONDS   60            /* HRV measure seconds */
    static float duration_total = 0.0f;
    static float collect_duration = 0.0f;
    static int HR_out = 0;
    /* RR parameter define  => for V30x */
#define RR_ENABLE_LHR             0
#define RR_ENABLE_RR              1
#define RR_SAMPLING_RATE         25
#define RR_COLLECTION_SECONDS    60
    static float rri = 0.0f;
    static float rri_time_point = 0.0f;
    static int rr = 0;

    int8_t alg_ch[3] = { 2, 1, 0 };
    /******************************************************************* */
    float trust_flag = 0.0f;
    float MEMS_RMS = 0.0f;
    float myHR = 0.0f;
    int ret_value = 0;
    float hr_grader = 0.0f;
    float mySpO2 = 0;
    uint8_t ReadyFlag = 0;
    float correlation = 0.0f;
    uint8_t no_value_reason = 0;
    int time_accu = 0;
    float SignalPeriodicity = 0.0f;
    float spo2_array[31] = { 0.0f };
    int count = 0;

    /******************************************************************** */

    /************** Open Spo2 ***************** // */
    spo2_version = SpO2_Version();
    spo2_buffer_size = SpO2_OpenSize();
    LOG_PRINT("SpO2_Version = %d , SpO2_Open buffer_size = %d \r\n", spo2_version, spo2_buffer_size);
    pxialg_buffer_spo2 = malloc(spo2_buffer_size);

    if (!pxialg_buffer_spo2) {
        LOG_PRINT("SpO2 => Out of memory  \n");
        return;
    }

    if (SpO2_Open(pxialg_buffer_spo2) != SPO2_MSG_SUCCESS) {
        LOG_PRINT("SpO2 => Open() failed \n");
        return;
    }

    /* SpO2 -parameter define   // */
    SpO2_SetInputRatioHighBound(88.0f);
    SpO2_SetInputRatioLowBound(78.0f);
    SpO2_SetInputModelScale(1.10f);

    SpO2_SetInputCoefHigh0(-2585.36108398438f);
    SpO2_SetInputCoefHigh1(81.7571716308594f);
    SpO2_SetInputCoefHigh2(-0.834556996822357f);
    SpO2_SetInputCoefHigh3(0.00285500008612871f);

    SpO2_SetInputCoefMid0(-107.54370880127f);
    SpO2_SetInputCoefMid1(6.00860118865967f);
    SpO2_SetInputCoefMid2(-0.0713479965925217f);
    SpO2_SetInputCoefMid3(0.000329000002238899f);

    SpO2_SetInputCoefLow0(24.6886558532715f);
    SpO2_SetInputCoefLow1(0.883448004722595f);
    SpO2_SetInputCoefLow2(-0.00488700019195676f);
    SpO2_SetInputCoefLow3(0.0000409999f);

    SpO2_SetIIRFilterRatio(0.5f);
    SpO2_SetInputCorrelationTh(0.850000078678131f);
    SpO2_SetInputRatioLow(0.05f);

    SpO2_SetInputFlagCheckHr(1);
    SpO2_SetMotionDetectionLevel(2.0f);
    SpO2_Set_Update_Sec(1);

    SpO2_Set_Init_Low_SpO2_Constrain(0.0);
    SpO2_SetOutputHighBound(100.0f);
    SpO2_SetOutputLowBound(60.0f);
    SpO2_Set_Keep_Init_SpO2_Bound(94.8f);
    SpO2_Set_Keep_Init_SpO2_Count_Th(15.0f);
    SpO2_Set_SpO2_Bias_Value(0.2f);
    SpO2_Set_SpO2_Outlier_Smooth_Coef(5.5f);
    SpO2_Set_SpO2_Decrease_Coef(0.5f);
    SpO2_SetSkipDataLen(25);

    SpO2_Set_Flag_Hold_Breathe_Mode(0);
    SpO2_Set_Input_Correlation_Th2(0.85000f);
    SpO2_Set_Correlation_Th2_Count(15.0f);
    SpO2_Set_Init_Low_SpO2_Th(94.5f);
    SpO2_Set_Motion_Rms_Th(3000.0f);
    SpO2_Set_Motion_Rms_Th2(1500.0f);
    SpO2_Set_Motion_MEMS_Th(0.0f);
    SpO2_Set_T1(0.85f);
    SpO2_Set_Spo2_Force_Output_Second(30.0f);

    Spo2_Set_Force_Output_Value(97.50f);        /* Good Signal Force SpO2 */
    Spo2_Set_Force_Output_Value2(95.00f);       /* Bad  Signal Force SpO2 */

    SpO2_Set_Init_Low_SpO2_Check_Sec(20);
    Spo2_Set_SpO2_First_Smooth_Th(95.0f);
    Spo2_Set_SpO2_First_Smooth_Sec(15);
    Spo2_Set_SpO2_Correlation_Smooth_Th(0.85f);
    SpO2_Set_Signal_Periodicity_Th(0.30f);

    SpO2_SetChMapping(alg_ch, 3);     /* Swap Channel */

    /************** Open HRV ***************** // */

    hrv_version = HRVGetVersion();
    hrv_buffer_size = HRVGetMemorySize(HRV_ENABLE_LHR, HRV_COLLECTION_SECONDS, HRV_SAMPLING_RATE);
    LOG_PRINT("HRVGetVersion() = %d , HRV_Open buffer_size = %d \n", hrv_version, hrv_buffer_size);
    pxialg_buffer_hrv = malloc(hrv_buffer_size);

    if (!pxialg_buffer_hrv) {
        LOG_PRINT("HRV => Out of memory \n");
        return;
    }

    if (!HRVOpen(pxialg_buffer_hrv)) {
        LOG_PRINT("HRV => Open() failed. \n");
        return;
    }

    /************** Open RR ***************** // */

    rr_version = RESPGetVersion();
    rr_buffer_size = RESPGetMemorySize(RR_ENABLE_LHR, RR_ENABLE_RR, RR_COLLECTION_SECONDS, RR_SAMPLING_RATE);
    LOG_PRINT("RR_Version = %d  , RR_Open buffer_size = %d \n", rr_version, rr_buffer_size);

    pxialg_buffer_rr = malloc(rr_buffer_size);
    if (!pxialg_buffer_rr) {
        LOG_PRINT("RR => Out of memory \n");
        return;
    }

    if (!RESPOpen(pxialg_buffer_rr)) {
        LOG_PRINT("RR => Open() failed. \n");
        return;
    }

    /************** Open HR ***************** // */
    hr_version = PxiAlg_Version();
    hr_buffer_size = PxiAlg_Query_Mem_Size();

    LOG_PRINT("HR_Version = %d , HR_Open buffer_size = %d\r\n", hr_version, hr_buffer_size);

    pxialg_buffer_hr = malloc(hr_buffer_size);

    if (!pxialg_buffer_hr) {
        LOG_PRINT("HR => Out of memory \n");
        return;
    }

    if (!PxiAlg_Open_Mem(pxialg_buffer_hr)) {
        LOG_PRINT("HR => Open() failed. \n");
        return;
    }

    /*// */
    PxiAlg_SetQualityThreshold(0.35f);
    PxiAlg_SetHRSmoothWeight(0.9f);
    PxiAlg_SetProcWindow(5.0f, 5.0f);
    PxiAlg_SetTimeoutLength(30.0f);
    PxiAlg_SetMemsScale(0);                 /*MEMS 2/4/8/16G : 0/1/2/3 */
    PxiAlg_SetSkipSampleNum(10);
    PxiAlg_SetMemsScaleBase(1, 0);          /*MEMS 2/4/8/16G : 0/1/2/3 */
    PxiAlg_SetForceOutputLink(15, 90, 60, 1, 0.9f);
    PxiAlg_SetNormalOutput(200, 40, 1);
    PxiAlg_SetForceRipple(3, 1);
    /*PxiAlg_SetForceOutput(30, 120, 45); */
    /*PxiAlg_SetForceOutputTime(10); */
    PxiAlg_SetPackage(1, 1);
    /*PxiAlg_SetDMode(0); */

    pah8series_data_t pxialg_data;

    /*-----------------------------------------------// */
    /*int32_t  index_count=0; */
    int32_t alg_count = 0;

    LOG_PRINT("ARRAY_SIZE = %d\n", array_szie(PAH815x_rawdata_one_key));
    /******************************************************************* */

    pxi_nrf_delay_ms(50);

    for (int i = 0; i < array_szie(PAH815x_rawdata_one_key); i++) {

        uint32_t touch_flag = PAH815x_rawdata_one_key[i][0];
        uint32_t time = duration_one_key[i];
        int ppg_count_per_ch = PAH815x_rawdata_one_key[i][1];
        int frame_number = frame_one_key[i];
        int mems_number = PAH815x_mems_one_key[i][0];
        uint32_t RAW_DATA[75] = { 0 };
        /*uint32_t  temp               =  0 ; */

        for (int j = 0; j < ppg_count_per_ch; j++) {
            RAW_DATA[j] = PAH815x_rawdata_one_key[i][j + 2];
        }

        for (int j = 0; j < (PAH815x_mems_one_key[i][0]); j++) {
            mems_data_raw[j].data[0] = PAH815x_mems_one_key[i][3 * j + 1];
            mems_data_raw[j].data[1] = PAH815x_mems_one_key[i][3 * j + 2];
            mems_data_raw[j].data[2] = PAH815x_mems_one_key[i][3 * j + 3];
        }

        pxialg_data.touch_flag = touch_flag;
        pxialg_data.time = time;
        pxialg_data.ppg_data = (int32_t *)RAW_DATA;
        pxialg_data.nf_ppg_channel = NF_PPG_CHANNEL;
        pxialg_data.nf_ppg_per_channel = ppg_count_per_ch / NF_PPG_CHANNEL;
        pxialg_data.frame_count = frame_number;
        pxialg_data.nf_mems = mems_number;
        pxialg_data.mems_data = (int16_t *)mems_data_raw;

        ret_value = PxiAlg_Entrance(&pxialg_data);

        alg_count = alg_count + PAH815x_rawdata_one_key[i][1] / NF_PPG_CHANNEL;

        /*if( ret_value == FLAG_DATA_READY) */
        if (PxiAlg_GetHrUpdateFlag()) {
            PxiAlg_HrGet(&myHR);
            PxiAlg_GetSigGrade(&hr_grader);
        }

        /*pxi_nrf_delay_ms(50); */
        SpO2_SetHrValue(myHR);
        SpO2_SetMems(mems_data_raw, pxialg_data.nf_mems);
        ret_value = SpO2_Process(1, NF_PPG_CHANNEL, pxialg_data.ppg_data, pxialg_data.nf_ppg_per_channel, pxialg_data.time);
        SpO2_GetSpO2(&mySpO2);
        SpO2_GetReadyFlag(&ReadyFlag);
        SpO2_info_t _spo2_detect_item;
        SpO2_GetInfo(&_spo2_detect_item);
        correlation = _spo2_detect_item.Noise;
        trust_flag = _spo2_detect_item.Output[3];
        no_value_reason = _spo2_detect_item.Output[4];
        MEMS_RMS = _spo2_detect_item.RMS;
        SpO2_GetPeriodicity(&SignalPeriodicity);

        /*pxi_nrf_delay_ms(50); */
        if (ret_value == 0 && (alg_count >= 25)) {
            alg_count = alg_count - 25;
            if (ReadyFlag > 0) {
                LOG_PRINT("myHR = "LOG_FLOAT_MARKER " ", LOG_FLOAT(myHR));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",grade = "LOG_FLOAT_MARKER " ", LOG_FLOAT(hr_grader));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",spo2 = "LOG_FLOAT_MARKER " ", LOG_FLOAT(mySpO2));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",correlation = "LOG_FLOAT_MARKER " ", LOG_FLOAT(correlation));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",trust_flag = "LOG_FLOAT_MARKER " ", LOG_FLOAT(trust_flag));
                /*nrf_delay_ms(10); */
                LOG_PRINT(", SignalPeriodicity = "LOG_FLOAT_MARKER " ", LOG_FLOAT(SignalPeriodicity));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",MEMS_RMS = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(MEMS_RMS));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",reason = %d \n", no_value_reason);
            }
            else {
                LOG_PRINT("myHR = "LOG_FLOAT_MARKER " ", LOG_FLOAT(myHR));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",grade = "LOG_FLOAT_MARKER " ", LOG_FLOAT(hr_grader));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",spo2 = "LOG_FLOAT_MARKER " ", LOG_FLOAT(mySpO2));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",correlation = "LOG_FLOAT_MARKER " ", LOG_FLOAT(correlation));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",trust_flag = "LOG_FLOAT_MARKER " ", LOG_FLOAT(trust_flag));
                /*nrf_delay_ms(10); */
                LOG_PRINT(", SignalPeriodicity = "LOG_FLOAT_MARKER " ", LOG_FLOAT(SignalPeriodicity));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",MEMS_RMS = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(MEMS_RMS));
                /*nrf_delay_ms(10); */
                LOG_PRINT(",reason = %d \n", no_value_reason);

                /*log_printf("  ,count_time = %d ", count_time); */
            }
#if defined(Optimize_SPO2_flow)
            time_accu = time_accu + pxialg_data.time;
            LOG_PRINT("SPO2_Test_Time = %d \n", time_accu);
            if (time_accu >= 30000) {
                spo2_array[count] = mySpO2;
                count = count + 1;

                LOG_PRINT("Over_30_sec_Stop_measurement\n");
                LOG_PRINT("This_meausrement_suggest_spo2_value is");

                bubblesort(spo2_array, count);

                if (count % 2 == 0) {
                    /*log_printf(" "LOG_FLOAT_MARKER" \n", LOG_FLOAT(spo2_array[count/2])); */
                    LOG_PRINT(" "LOG_FLOAT_MARKER "\n", LOG_FLOAT((spo2_array[(int)(count / 2)] + spo2_array[(int)(count / 2) - 1]) / 2.0f));
                }
                else {
                    LOG_PRINT(" "LOG_FLOAT_MARKER "\n", LOG_FLOAT(spo2_array[(int)(count / 2)] * 1.0f));
                }

                count = 0;
                /*add sensor stop here */
            }
            else {
                if (mySpO2 > 0) {
                    spo2_array[count] = mySpO2;
                    count = count + 1;
                }
            }
#endif
        }
        else {

            switch (ret_value) {
                case SPO2_MSG_ALG_NOT_OPEN:
                    /*LOG_PRINT("Algorithm is not initialized. \n"); */
                    break;

                case SPO2_MSG_ALG_REOPEN:
                    /*LOG_PRINT("Algorithm is re initialized. \n"); */
                    break;

                case SPO2_MSG_ALG_NOT_SUPPORT:
                    /*LOG_PRINT("Algorithm is not support. \n"); */
                    break;

                default:
                    /*LOG_PRINT("Algorithm unhandle error = %d \n", ret_value); */
                    break;
            }
        }

        float timeInterval = (float)duration_one_key[i] / (ppg_count_per_ch / NF_PPG_CHANNEL);

        for (int j = 0; j < ppg_count_per_ch / NF_PPG_CHANNEL; j++) {
            int green = PAH815x_rawdata_one_key[i][NF_PPG_CHANNEL * j + 2];

            HRVSetDiffTime(timeInterval, 1);

            HRVProcess(touch_flag, (float)green);

            RESPProcess(touch_flag, (float)green, timeInterval);

            duration_total += timeInterval;
            collect_duration += timeInterval;

            if (HHRVGetOnlineRRIReportFlag() == 1) {
                rri = HHRVGetOnlineRRI();
                rri_time_point = HHRVGetOnlineRRITimePoint();
                /*rri_confidence      = HHRVGetOnlineRRIConfidenceLevel(); */
                rr = RESPGetRR();
                LOG_PRINT("rri = %f,  rri_time_point = %f, rr= %d,  \n", rri, rri_time_point, rr);
            }

            if (collect_duration > (HRV_COLLECTION_SECONDS * 1000)) {
                LOG_PRINT("  collect_duration = %f \n", collect_duration);
                LOG_PRINT("\n");
                float SDNN = 0;
                int HRAvg = 0;
                int Anomaly_Flag = 0;
                HRAvg = HRVGetHRAvg();
                SDNN = HRVGetSDNN();
                float quality = HRVGetRRIQuality();
                Anomaly_Flag = HRVGetAnomalyFlag();
                LOG_PRINT("HRAvg = %d  SDNN = %f  HRV_Quality = %f   Anomaly_Flag= %d \n", HRAvg, SDNN, quality, Anomaly_Flag);

                pxi_nrf_delay_ms(50);

                if (quality > 0.4f) {
                    LOG_PRINT("HRV_Quality Good\n");
                }
                else {
                    LOG_PRINT("HRV_Quality Weak\n");
                }

                HRVClose();
                return;
            }
        }
        HR_out = HRVGetHRAvg();
        /*LOG_PRINT("  collect_duration = %f ", duration_total); */
        LOG_PRINT("HR_out = %d \n", HR_out);
    }

    /*am_util_stdio_printf("Out of memory. \n"); */
    pxi_nrf_delay_ms(50);
    SpO2_Close();
    RESPClose();
    PxiAlg_Close();

    free(pxialg_buffer_spo2);
    free(pxialg_buffer_hr);
    free(pxialg_buffer_hrv);
    free(pxialg_buffer_rr);
    return;
}
