/* c */
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "pah_815x_comm.h"
#include "pah_815x_config.h"
#include "pah_815x_main.h"
#include "pah_one_key_measurement_alg_2.h"

/* SPO2 algorithm */
#include "pxialg_spo2.h"
/* HR   algorithm */
#include "pxialg.h"
/* HRV  algorithm */
#include "pxialg_hrv.h"
/* RR   algorithm */
#include "pxialg_rr_v30x.h"

typedef struct {
    /* pxialg */
    void *pxialg_buffer_spo2;
    void *pxialg_buffer_hr;
    void *pxialg_buffer_hrv;
    void *pxialg_buffer_rr;

    pah8series_data_t pxialg_data;
    bool pxialg_has_init;
    uint64_t last_report_time;
    uint32_t Expo_time[3];
    uint8_t LEDDAC[3];
    alg_status_e alg_status;
    uint8_t Tuning;
    uint16_t Touch_data;

    /* HRV */
    float collect_duration;
    uint8_t has_got_sdnn;
    uint8_t has_time_out;
} main_one_key_measurement_2_state_s;

/* HRV parameter defiene */
#define HRV_ENABLE_LHR            1
#define HRV_SAMPLING_RATE        25
#define HRV_COLLECTION_SECONDS   60    /* HRV measure seconds */
static float duration_total = 0;
/* RR parameter define  => for V307 */
#define RR_ENABLE_LHR             0
#define RR_ENABLE_RR              1
#define RR_SAMPLING_RATE         25
#define RR_COLLECTION_SECONDS    60

static bool need_log_header = true;
static SpO2_info_t _spo2_detect_item;
static main_one_key_measurement_2_state_s _state;
static SpO2_mems_t mems_data_raw[PPG_BUF_MAX_SPO2];

static uint32_t data_buf_count_alg = 0;

static uint8_t no_value_reason = 0;
static int time_accu = 0;
static float SignalPeriodicity = 0.0f;
static float spo2_array[31] = { 0.0f };
static int count = 0;

static float myHR = 0.0f;
static float myHR_opt = 0.0f;
static float mySpO2 = 0.0f;
static float hr_grader = 0.0f;
static float HR_temp = 0.0f;
static uint8_t mySPO2_ReadyFlag = 0;
/*static uint8_t  mySPO2_ReadyFlag_out    = 0   ; */
static float correlation = 0.0f;
static float trust_flag = 0.0f;
static float MEMS_RMS = 0.0f;

static float rri = 0.0f;
static float rri_time_point = 0.0f;
/*static    int      rri_confidence         =0     ; */
static int rr = 0;

/*============================================================================
   STATIC FUNCTION PROTOTYPES
   ============================================================================*/

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode);
static void log_pah8series_data(const pah8series_data_t *data);
static bool one_key_measurement_2_process(pah8series_data_t *pxialg_data, uint32_t ch_num);
static uint8_t one_key_measurement_2_calculate(pah8series_data_t *pxialg_data);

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

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode)
{
    /*log pah8series data header */
    /* (1)Using total channel numbers; */
    /* (2)reserved; */
    /* (3)reserved; */
    /* (4)IR channel number; */
    /* (5)MEMS mode 0:2G, 1:4G, 2:8G */
    /*LOG_PRINT("PPG CH#, %d, %d, %d, %d, %d\n", ch_num, get_ppg_setting_version(), 0, ir_ch_num, g_sensor_mode); */
    /*LOG_PRINT("PPG CH#, %d, %d, %d, %d\n", ch_num, 0, ir_ch_num, g_sensor_mode); */
    LOG_PRINT("PPG CH#, %d, %d, %d, %d, %d\n", ch_num, 0, 0, ir_ch_num, g_sensor_mode);
}

static void log_pah8series_data(const pah8series_data_t *pxialg_data)
{
    int i = 0;
    uint32_t *ppg_data = (uint32_t *)pxialg_data->ppg_data;
    int16_t *mems_data = pxialg_data->mems_data;
    int data_num = pxialg_data->nf_ppg_channel * pxialg_data->nf_ppg_per_channel;

    LOG_PRINT("Frame Count, %d \n", pxialg_data->frame_count);
    LOG_PRINT("Time, %d \n", pxialg_data->time);
    LOG_PRINT("PPG, %d, %d, ", pxialg_data->touch_flag, data_num);
    for (i = 0; i < data_num; ++i) {
        LOG_PRINT("%d, ", *ppg_data);
        ppg_data++;
    }
    LOG_PRINT("\n");
    LOG_PRINT("MEMS, %d, ", pxialg_data->nf_mems);
    for (i = 0; i < (pxialg_data->nf_mems * 3); ++i) {
        LOG_PRINT("%d, ", *mems_data);
        mems_data++;
    }
    LOG_PRINT("\n");
}

bool  report_fifo_data_one_key_measurement_2(uint32_t ppg_timestamp,
                                             uint32_t time_period,
                                             uint32_t *ppg_data,
                                             uint32_t ppg_size,
                                             uint32_t ch_num,
                                             int16_t *acc_data,
                                             uint8_t acc_size,
                                             uint8_t *got_sdnn,
                                             uint8_t is_touched)
{
/*    ALG_PRINT("time_period = %d  timestamp =%d \n", time_period , ppg_timestamp); */

    _state.pxialg_data.mems_data = acc_data;
    _state.pxialg_data.nf_mems = acc_size;
    _state.pxialg_data.touch_flag = is_touched < 2 ? 1 : 0;
    _state.pxialg_data.time = time_period;
    _state.pxialg_data.ppg_data = (int32_t *)ppg_data;

    _state.pxialg_data.nf_ppg_channel = ch_num;
    _state.pxialg_data.nf_ppg_per_channel = ppg_size;
    ++_state.pxialg_data.frame_count;

    one_key_measurement_2_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
    *got_sdnn = _state.has_got_sdnn;

    return true;
}

static bool one_key_measurement_2_process(pah8series_data_t *pxialg_data, uint32_t ch_num)
{

    /* log header */
    if (need_log_header) {
        need_log_header = false;
        log_pah8series_data_header(ch_num, PPG_IR_CH_NUM, ALG_GSENSOR_MODE);
    }

    log_pah8series_data(&_state.pxialg_data);

    data_buf_count_alg += _state.pxialg_data.nf_ppg_per_channel;

/*    alg_cal_en = 1 ; */

/*    LOG_PRINT("data_buf_count = %d data_buf_count_alg = %d  \n",data_buf_count, data_buf_count_alg); */
    one_key_measurement_2_calculate(&_state.pxialg_data);
    return true;
}

static uint8_t one_key_measurement_2_calculate(pah8series_data_t *pxialg_data)
{

    int i;
/*    float   temp             =0.0f   ; */
    int8_t alg_ch[3] = { 2, 1, 0 };

#if defined(ENABLE_PXI_ALG_One_Key_Measurement_2)
    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {

        int spo2_version = 0;
        int hrv_version = 0;
        int rr_version = 0;
        int hr_version = 0;

        uint32_t spo2_buffer_size = 0;
        uint32_t hrv_buffer_size = 0;
        uint32_t rr_buffer_size = 0;
        uint32_t hr_buffer_size = 0;

        /************** Open Spo2 ***************** // */
        spo2_version = SpO2_Version();
        spo2_buffer_size = SpO2_OpenSize();
        LOG_PRINT("SpO2_Version = %d , SpO2_Open buffer_size = %d \r\n", spo2_version, spo2_buffer_size);
        _state.pxialg_buffer_spo2 = malloc(spo2_buffer_size);

        if (!_state.pxialg_buffer_spo2) {
            LOG_PRINT("SpO2 => Out of memory  \n");
            return false;
        }

        if (SpO2_Open(_state.pxialg_buffer_spo2) != SPO2_MSG_SUCCESS) {
            LOG_PRINT("SpO2 => Open() failed \n");
            return false;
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

        Spo2_Set_Force_Output_Value(97.50f);    /* Good Signal Force SpO2 */
        Spo2_Set_Force_Output_Value2(95.00f);   /* Bad  Signal Force SpO2 */

        SpO2_Set_Init_Low_SpO2_Check_Sec(20);
        Spo2_Set_SpO2_First_Smooth_Th(95.0f);
        Spo2_Set_SpO2_First_Smooth_Sec(15);
        Spo2_Set_SpO2_Correlation_Smooth_Th(0.85f);
        SpO2_Set_Signal_Periodicity_Th(0.30f);

        SpO2_SetChMapping(alg_ch, 3); /* Swap Channel */

        no_value_reason = 0;
        time_accu = 0;
        SignalPeriodicity = 0.0f;

        /************** Open HRV ***************** // */

        hrv_version = HRVGetVersion();
        hrv_buffer_size = HRVGetMemorySize(HRV_ENABLE_LHR, HRV_COLLECTION_SECONDS, HRV_SAMPLING_RATE);
        LOG_PRINT("HRVGetVersion() = %d , HRV_Open buffer_size = %d \n", hrv_version, hrv_buffer_size);
        _state.pxialg_buffer_hrv = malloc(hrv_buffer_size);

        if (!_state.pxialg_buffer_hrv) {
            LOG_PRINT("HRV => Out of memory \n");
            return false;
        }

        if (!HRVOpen(_state.pxialg_buffer_hrv)) {
            LOG_PRINT("HRV => Open() failed. \n");
            return false;
        }

        /************** Open RR ***************** // */

        rr_version = RESPGetVersion();
        rr_buffer_size = RESPGetMemorySize(RR_ENABLE_LHR, RR_ENABLE_RR, RR_COLLECTION_SECONDS, RR_SAMPLING_RATE);
        LOG_PRINT("RR_Version = %d  , RR_Open buffer_size = %d \n", rr_version, rr_buffer_size);

        _state.pxialg_buffer_rr = malloc(rr_buffer_size);
        if (!_state.pxialg_buffer_rr) {
            LOG_PRINT("RR => Out of memory \n");
            return false;
        }

        if (!RESPOpen(_state.pxialg_buffer_rr)) {
            LOG_PRINT("RR => Open() failed. \n");
            return false;
        }

        /************** Open HR ***************** // */
        hr_version = PxiAlg_Version();
        hr_buffer_size = PxiAlg_Query_Mem_Size();

        LOG_PRINT("HR_Version = %d , HR_Open buffer_size = %d\r\n", hr_version, hr_buffer_size);

        _state.pxialg_buffer_hr = malloc(hr_buffer_size);

        if (!_state.pxialg_buffer_hr) {
            LOG_PRINT("HR => Out of memory \n");
            return false;
        }

        if (!PxiAlg_Open_Mem(_state.pxialg_buffer_hr)) {
            LOG_PRINT("HR => Open() failed. \n");
            return false;
        }

        /*// */
        PxiAlg_SetQualityThreshold(0.35f);
        PxiAlg_SetHRSmoothWeight(0.9f);
        PxiAlg_SetProcWindow(5.0f, 5.0f);
        PxiAlg_SetTimeoutLength(30.0f);
        PxiAlg_SetMemsScale(0);             /*MEMS 2/4/8/16G : 0/1/2/3 */
        PxiAlg_SetSkipSampleNum(10);
        PxiAlg_SetMemsScaleBase(1, 0);      /*MEMS 2/4/8/16G : 0/1/2/3 */
        PxiAlg_SetForceOutputLink(15, 90, 60, 1, 0.9f);
        PxiAlg_SetNormalOutput(200, 40, 1);
        PxiAlg_SetForceRipple(3, 1);
        /*PxiAlg_SetForceOutput(30, 120, 45); */
        /*PxiAlg_SetForceOutputTime(10); */
        PxiAlg_SetPackage(1, 1);
        /*PxiAlg_SetDMode(0); */

        _state.pxialg_has_init = true;
    }

    /*==============Run SpO2 & HR Process==============// */
    int ret_value = 0;

    ret_value = PxiAlg_Entrance(pxialg_data);

    if (PxiAlg_GetHrUpdateFlag()) {
        PxiAlg_HrGet(&myHR);
        uint8_t ready_flag = PxiAlg_GetReadyFlag();
        PxiAlg_GetSigGrade(&hr_grader);
    }

    for (i = 0; i < pxialg_data->nf_mems; i++) {
        mems_data_raw[i].data[0] = _state.pxialg_data.mems_data[i * 3];
        mems_data_raw[i].data[1] = _state.pxialg_data.mems_data[i * 3 + 1];
        mems_data_raw[i].data[2] = _state.pxialg_data.mems_data[i * 3 + 2];
    }

    SpO2_SetMems(mems_data_raw, pxialg_data->nf_mems);
    /*ret_value = SpO2_Process(1, pxialg_data->nf_ppg_channel, pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel); */
    ret_value = SpO2_Process(1, pxialg_data->nf_ppg_channel, pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel, pxialg_data->time);
    SpO2_GetSpO2(&mySpO2);
    SpO2_GetReadyFlag(&mySPO2_ReadyFlag);
    SpO2_GetInfo(&_spo2_detect_item);
    correlation = _spo2_detect_item.Noise;
    trust_flag = _spo2_detect_item.Output[3];
    no_value_reason = _spo2_detect_item.Output[4];
    MEMS_RMS = _spo2_detect_item.RMS;
    SpO2_GetPeriodicity(&SignalPeriodicity);

    if ((ret_value == 0) && (data_buf_count_alg >= 25)) {
        data_buf_count_alg = data_buf_count_alg - 25;
/*        mySPO2_ReadyFlag_out=alg_status_process; */
        if (mySPO2_ReadyFlag > 0) {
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
        }
#if defined(Optimize_SPO2_flow)
        time_accu = time_accu + pxialg_data->time;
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
/*        mySPO2_ReadyFlag_out = 0 ; */
        switch (ret_value) {
            case SPO2_MSG_ALG_NOT_OPEN:
                /*ALG_PRINT("Algorithm is not initialized. \n"); */
                break;
            case SPO2_MSG_ALG_REOPEN:
                /*ALG_PRINT("Algorithm is re initialized. \n"); */
                break;
            case SPO2_MSG_ALG_NOT_SUPPORT:
                /*ALG_PRINT("Algorithm is not support. \n"); */
                break;
            default:
                /*ALG_PRINT("Algorithm unhandle error = %d \n", ret_value); */
                break;
        }
    }

    /*==============Run HRV & RR Process==============// */

    uint32_t duration = pxialg_data->time;
    const uint32_t *ppg_data = (const uint32_t *)pxialg_data->ppg_data;
    uint32_t ppg_count_per_ch = pxialg_data->nf_ppg_per_channel;
    uint32_t ppg_ch_num = pxialg_data->nf_ppg_channel;
    uint8_t touch_flag = pxialg_data->touch_flag;
/*    int nf_mems               =pxialg_data->nf_mems ; */
/*    int16_t *mems_data        =pxialg_data->mems_data; */

    uint32_t green1_index = 0; /*green2_index = 0, green3_index = 0; */

    float duration_new = 0;

    if (_state.has_got_sdnn) {
        return 1;
    }

    duration_new = (float)duration;
    float timeInterval = duration_new / ppg_count_per_ch;
    LOG_PRINT("timeInterval = %f  \n", timeInterval);

    for (int j = 0; j < ppg_count_per_ch; ++j) {

        uint32_t CH_1 = ppg_data[j * ppg_ch_num + green1_index];  /* Green */
        /*LOG_PRINT("CH_1 = %d \n", CH_1); */

        /* If using Interrupt mode call this API */
        HRVSetDiffTime(timeInterval, 1);

        HRVProcess(touch_flag, (float)CH_1);

        RESPProcess(touch_flag, (float)CH_1, timeInterval);

        duration_total += timeInterval;

        _state.collect_duration += timeInterval;
        /*LOG_PRINT("collect_duration = %d \n", (int)_hrv_state.collect_duration); */

        if (HHRVGetOnlineRRIReportFlag() == 1) {
            rri = HHRVGetOnlineRRI();
            rri_time_point = HHRVGetOnlineRRITimePoint();
            /*rri_confidence      = HHRVGetOnlineRRIConfidenceLevel(); */
            rr = RESPGetRR();
            LOG_PRINT("rri = %f,  rri_time_point = %f, rr= %d,  \n", rri, rri_time_point, rr);
        }

        if (_state.collect_duration > (HRV_COLLECTION_SECONDS * 1000)) {
            /*int grade=100; */
            int HRAvg = HRVGetHRAvg();
            float SDNN = HRVGetSDNN();
            int Anomaly_Flag = HRVGetAnomalyFlag();
            float SQ = HRVGetRRIQuality();

            LOG_PRINT("HRAvg = %d  SDNN = %f  HRV_Quality = %f  Anomaly_Flag= %d \n", HRAvg, SDNN, SQ, Anomaly_Flag);

            if (SQ > 0.4f) {
                LOG_PRINT("HRV_Quality Good\n");
            }
            else {
                LOG_PRINT("HRV_Quality Weak\n");
            }

            one_key_measurement_2_close();
            _state.has_got_sdnn = 1;

            return 1;
        }
    }
    LOG_PRINT("total_duration = %f  ", duration_total);
    LOG_PRINT(" , collect_duration = %d \n", (int)_state.collect_duration);

#endif
    return true;
}

void one_key_measurement_2_close(void)
{
#if defined(ENABLE_PXI_ALG_One_Key_Measurement_2)
    memset(&_state, 0, sizeof(_state));
    /*if (_state.pxialg_has_init) */
    /*{ */
    _state.pxialg_has_init = false;
    need_log_header = true;
    PxiAlg_Close();
/*        data_buf_count          = 0 ; */
    data_buf_count_alg = 0;
    time_accu = 0;

    SpO2_Close();

    /*_state.pxialg_buffer_spo2 = NULL; */
    free(_state.pxialg_buffer_spo2);
    free(_state.pxialg_buffer_hr);
    myHR = 0.0f;
    mySpO2 = 0.0f;
    mySPO2_ReadyFlag = 0.0f;
    hr_grader = 0.0f;
    trust_flag = 0.0f;
    MEMS_RMS = 0.0f;

    HRVClose();
    free(_state.pxialg_buffer_hrv);

    RESPClose();
    free(_state.pxialg_buffer_rr);
    rri = 0.0f;
    rri_time_point = 0.0f;

    rr = 0;

    /*LOG_PRINT("_One_Key_Measurement_Close\n"); */
    /*} */
#endif
}
