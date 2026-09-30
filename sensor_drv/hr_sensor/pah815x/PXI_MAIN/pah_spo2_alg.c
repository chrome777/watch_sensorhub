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

/* SPO2 algorithm */
#include "pxialg_spo2.h"
#include "pah_spo2_alg.h"
/* HR   algorithm */
#include "pxialg.h"

typedef struct {
    /* pxialg */
    void *pxialg_buffer_spo2;
    void *pxialg_buffer_hr;
    pah8series_data_t pxialg_data;
    bool pxialg_has_init;
    uint64_t last_report_time;
    uint32_t Expo_time[3];
    uint8_t LEDDAC[3];
    alg_status_e alg_status;
    uint8_t Tuning;
    uint16_t Touch_data;
} main_spo2_state_s;

static bool need_log_header = true;
static SpO2_info_t _spo2_detect_item;
static main_spo2_state_s _state;
static SpO2_mems_t mems_data_raw[PPG_BUF_MAX_SPO2];

static uint8_t alg_cal_en = 0;
static uint32_t data_buf_count = 0;
static uint32_t data_buf_count_spo2_alg = 0;
static uint32_t data_buf_num = 0;

static float myHR = 0.0f;
static float mySpO2 = 0.0f;
static float hr_grader = 0.0f;
static uint8_t mySPO2_ReadyFlag = 0;
/*static uint8_t  mySPO2_ReadyFlag_out   = 0   ; */
static float correlation = 0.0f;
static float trust_flag = 0.0f;
static float MEMS_RMS = 0.0f;

static uint8_t no_value_reason = 0;
static int time_accu = 0;
static float SignalPeriodicity = 0.0f;
static float spo2_array[31] = { 0.0f };
static int count = 0;

static uint8_t spo2_time_out_flag = 0;

static uint8_t spo2_Optimize_Enable_flag = 0;
/*============================================================================
   STATIC FUNCTION PROTOTYPES
   ============================================================================*/

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode);
static void log_pah8series_data(const pah8series_data_t *data);
static bool spo2_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num);
static void spo2_algorithm_calculate_run(void);
static uint8_t spo2_algorithm_calculate(pah8series_data_t *pxialg_data);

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

void spo2_log_printf(char s, float f)
{
    LOG_PRINT("%s= "LOG_FLOAT_MARKER "   \n", s, LOG_FLOAT(f));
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
    uint32_t i = 0;
    uint32_t *ppg_data = (uint32_t *)pxialg_data->ppg_data;
    int16_t *mems_data = pxialg_data->mems_data;
    uint32_t data_num = pxialg_data->nf_ppg_channel * pxialg_data->nf_ppg_per_channel;

    LOG_PRINT("Frame Count, %d \n", pxialg_data->frame_count);
    LOG_PRINT("Time, %d \n", pxialg_data->time);
    LOG_PRINT("PPG, %d, %d, ", pxialg_data->touch_flag, data_num);
#if 0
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
#else
    LOG_PRINT("\n");
    for (uint32_t i = 0; i < data_num; ++i) {
        if (i % DATA_LOG_LEN == 0) {
            LOG_PRINT("\n");
        }

        LOG_PRINT("%d, ", *ppg_data);
        ppg_data++;
    }
    LOG_PRINT("\n");

    LOG_PRINT("MEMS, %d, \n", pxialg_data->nf_mems);
    for (i = 0; i < (pxialg_data->nf_mems * 3); ++i) {
        if (i % DATA_LOG_LEN == 0) {
            LOG_PRINT("\n");
        }

        LOG_PRINT("%d, ", *mems_data);
        mems_data++;
    }
    LOG_PRINT("\n");
#endif
}

bool  report_fifo_data_spo2(uint32_t ppg_timestamp,
                            uint32_t time_period,
                            uint32_t *ppg_data,
                            uint32_t ppg_size,
                            uint32_t ch_num,
                            int16_t *acc_data,
                            uint8_t acc_size,
                            uint8_t *got_time_out,
                            uint8_t is_touched,
                            uint8_t spo2_Optimize_Enable)
{
/*    ALG_PRINT("time_period = %d  timestamp =%d \n", time_period , ppg_timestamp); */
    (void)ppg_timestamp;
    spo2_Optimize_Enable_flag = spo2_Optimize_Enable;
    _state.pxialg_data.mems_data = acc_data;
    _state.pxialg_data.nf_mems = acc_size;
    _state.pxialg_data.touch_flag = is_touched < 2 ? 1 : 0;
    _state.pxialg_data.time = time_period;
    _state.pxialg_data.ppg_data = (int32_t *)ppg_data;

    _state.pxialg_data.nf_ppg_channel = ch_num;
    _state.pxialg_data.nf_ppg_per_channel = ppg_size;
    ++_state.pxialg_data.frame_count;

    spo2_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
    *got_time_out = spo2_time_out_flag;

    return true;
}

bool spo2_data_into_spo2_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, uint8_t *got_time_out, uint8_t *ppg_work_status)
{
    bool ret = false;

    if (get_ppg_data_ready()) {
        ret = report_fifo_data_spo2((uint32_t)data->end_timestamp, data->duration, (uint32_t *)data->ppg_raw_data, data->sample_num_per_ch, data->ch_num, acc_data, acc_num /*acc_num*/, got_time_out, data->is_touched, 1);
        clear_ppg_data_ready();
    }

    if (get_ppg_enable() != *ppg_work_status) {
        spo2_algorithm_close();
        *ppg_work_status = get_ppg_enable();
    }

    if (*got_time_out == 1 && get_ppg_enable() == 1) {
        pah_sensor_stop();
        spo2_algorithm_close();
    }

    return ret;
}

static bool spo2_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num)
{
    (void)pxialg_data;
    /*uint8_t *ppg_data = (uint8_t *)_state.pxialg_data.ppg_data; */

    /* log header */
    if (need_log_header) {
        need_log_header = false;
        log_pah8series_data_header(ch_num, PPG_IR_CH_NUM, ALG_GSENSOR_MODE);
    }

    log_pah8series_data(&_state.pxialg_data);
    data_buf_count_spo2_alg += _state.pxialg_data.nf_ppg_per_channel;
    alg_cal_en = 1;
    LOG_PRINT("data_buf_count = %d data_buf_count_spo2_alg = %d  \n", data_buf_count, data_buf_count_spo2_alg);
    spo2_algorithm_calculate_run();
    return true;
}

static void spo2_algorithm_calculate_run(void)
{
    if (alg_cal_en == 1) {
        alg_cal_en = 0;
        data_buf_num = data_buf_count;
        data_buf_count = 0;

        uint32_t qq1 = (uint32_t)sensor_get_ms();
        spo2_algorithm_calculate(&_state.pxialg_data);
        uint32_t qq2 = (uint32_t)sensor_get_ms();
        LOG_PRINT("Cal time = %d data_buf_num = %d  \n", qq2 - qq1, data_buf_num);
    }
}

static uint8_t spo2_algorithm_calculate(pah8series_data_t *pxialg_data)
{

    uint32_t i;
    int8_t alg_ch[2] = { 1, 0 };

#if defined(ENABLE_PXI_ALG_SPO2)
    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {

        int version = 0;
        uint32_t buffer_size = 0;

        version = SpO2_Version();
        LOG_PRINT("SpO2_Version = %d \r\n", version);

        buffer_size = SpO2_OpenSize();
        LOG_PRINT("SpO2_Open buffer_size = %d \n", buffer_size);

        _state.pxialg_buffer_spo2 = malloc(buffer_size);
        if (!_state.pxialg_buffer_spo2) {
            LOG_PRINT("SpO2_buffer_size_not enough \n");
            return false;
        }

        if (SpO2_Open(_state.pxialg_buffer_spo2) != SPO2_MSG_SUCCESS) {
            LOG_PRINT("SpO2_algorithm_open_fail \n");
            return false;
        }

        SpO2_SetChMapping(alg_ch, 2);
        SpO2_SetInputRatioHighBound(92.0f);
        SpO2_SetInputRatioLowBound(80.0f);
        SpO2_SetInputModelScale(1.04999995231628f);

        SpO2_SetInputCoefHigh0(-1433.84204101563f);
        SpO2_SetInputCoefHigh1(46.4402885437012f);
        SpO2_SetInputCoefHigh2(-0.476467996835709f);
        SpO2_SetInputCoefHigh3(0.00165400002151728f);

        SpO2_SetInputCoefMid0(1003.05541992188f);
        SpO2_SetInputCoefMid1(-33.291389465332f);
        SpO2_SetInputCoefMid2(0.395316988229752f);
        SpO2_SetInputCoefMid3(-0.00153100001625717f);

        SpO2_SetInputCoefLow0(44.7348022460938f);
        SpO2_SetInputCoefLow1(0.556814014911652f);
        SpO2_SetInputCoefLow2(-0.00228899996727705f);
        SpO2_SetInputCoefLow3(0.0000209999f);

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
        SpO2_Set_SpO2_Bias_Value(0.5f);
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

        /* static  Hr */
        version = PxiAlg_Version();
        LOG_PRINT("HR_Version = %d \r\n", version);

        uint32_t Query_Mem_Size = PxiAlg_Query_Mem_Size();
        LOG_PRINT("HR_Mem_Size = %d \r\n", Query_Mem_Size);

        _state.pxialg_buffer_hr = malloc(Query_Mem_Size);
        if (!_state.pxialg_buffer_hr) {
            LOG_PRINT("SpO2_HR_buffer_size_not enough \n");
            return false;
        }

        PxiAlg_Open_Mem(_state.pxialg_buffer_hr);

        /*// */
        PxiAlg_SetQualityThreshold(0.35f);
        PxiAlg_SetHRSmoothWeight(0.9f);
        PxiAlg_SetProcWindow(5.0f, 5.0f);
        PxiAlg_SetTimeoutLength(30.0f);
        PxiAlg_SetMemsScale(ALG_GSENSOR_MODE);              /*MEMS 2/4/8/16G : 0/1/2/3 */
        PxiAlg_SetSkipSampleNum(10);
        PxiAlg_SetMemsScaleBase(ALG_GSENSOR_MODE, 0);       /*MEMS 2/4/8/16G : 0/1/2/3 */
        PxiAlg_SetForceOutputLink(15, 90, 60, 1, 0.9f);
        PxiAlg_SetNormalOutput(200, 40, 1);
        PxiAlg_SetForceRipple(3, 1);
        /*PxiAlg_SetForceOutput(30, 120, 45); */
        /*PxiAlg_SetForceOutputTime(10); */
        PxiAlg_SetPackage(1, 1);

        time_accu = 0;
        memset(spo2_array, 0, sizeof(*spo2_array));
        count = 0;

        spo2_time_out_flag = 0;

        _state.pxialg_has_init = true;
    }
    int ret_value = 0;
    uint32_t qq1 = (uint32_t)sensor_get_ms();
    ret_value = PxiAlg_Entrance(pxialg_data);
    uint32_t qq2 = (uint32_t)sensor_get_ms();
    if (PxiAlg_GetHrUpdateFlag()) {
        PxiAlg_HrGet(&myHR);
        uint8_t ready_flag = PxiAlg_GetReadyFlag();
        LOG_PRINT("ready_flag = %d  \n", ready_flag);
        PxiAlg_GetSigGrade(&hr_grader);
        set_hr_result((int)myHR);
    }

    for (i = 0; i < pxialg_data->nf_mems; i++) {
        mems_data_raw[i].data[0] = _state.pxialg_data.mems_data[i * 3];
        mems_data_raw[i].data[1] = _state.pxialg_data.mems_data[i * 3 + 1];
        mems_data_raw[i].data[2] = _state.pxialg_data.mems_data[i * 3 + 2];
    }
    uint32_t qq3 = (uint32_t)sensor_get_ms();
    SpO2_SetHrValue(((int)myHR));
    SpO2_SetMems(mems_data_raw, pxialg_data->nf_mems);
    /*ret_value = SpO2_Process(1, pxialg_data->nf_ppg_channel, pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel); */
    ret_value = SpO2_Process(1, pxialg_data->nf_ppg_channel, (int *)pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel, pxialg_data->time);
    SpO2_GetSpO2(&mySpO2);
    SpO2_GetReadyFlag(&mySPO2_ReadyFlag);
    SpO2_GetInfo(&_spo2_detect_item);
    correlation = _spo2_detect_item.Noise;
    trust_flag = _spo2_detect_item.Output[3];
    no_value_reason = _spo2_detect_item.Output[4];
    MEMS_RMS = _spo2_detect_item.RMS;
    SpO2_GetPeriodicity(&SignalPeriodicity);
    uint32_t qq4 = sensor_get_ms();

    LOG_PRINT("Cal_time_HR = %d Cal_time_SPO2 = %d  \n", qq2 - qq1, qq4 - qq3);

#if defined(Optimize_SPO2_flow)
    if (spo2_Optimize_Enable_flag == 1) {
        time_accu = time_accu + pxialg_data->time;
    }
#endif
    if (ret_value == 0 && (data_buf_count_spo2_alg >= 25)) {
        data_buf_count_spo2_alg = data_buf_count_spo2_alg - 25;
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

/*                float  new_spo2=mySpO2; */

#if defined(Optimize_SPO2_flow)
        if (spo2_Optimize_Enable_flag == 1) {
            /*time_accu=time_accu+pxialg_data->time; */
            LOG_PRINT("SPO2_Test_Time = %d \n", time_accu);
            if (time_accu >= 31000) {
                spo2_array[count] = mySpO2;
                count = count + 1;

                LOG_PRINT("Over_30_sec_Stop_measurement\n");
                LOG_PRINT("This_meausrement_suggest_spo2_value is");

                bubblesort(spo2_array, count);

                if (count % 2 == 0) {
                    /*log_printf(" "LOG_FLOAT_MARKER" \n", LOG_FLOAT(spo2_array[count/2])); */
                    LOG_PRINT(" "LOG_FLOAT_MARKER " \n", LOG_FLOAT((spo2_array[(int)(count / 2)] + spo2_array[(int)(count / 2) - 1]) / 2.0f));
                    set_spo2_result((int)((spo2_array[(int)(count / 2)] + spo2_array[(int)(count / 2) - 1]) / 2.0f + 0.5f));
                }
                else {
                    LOG_PRINT(" "LOG_FLOAT_MARKER "\n", LOG_FLOAT(spo2_array[(int)(count / 2)] * 1.0f));
                    set_spo2_result((int)(spo2_array[(int)(count / 2)] * 1.0f + 0.5f));
                }

                spo2_time_out_flag = 1;
                count = 0;
                /*add sensor stop here */
            }
            else {
                if (mySpO2 > 0) {
                    spo2_array[count] = mySpO2;
                    count = count + 1;
                }
            }
        }
#endif
    }
    else {

        switch (ret_value) {
            case SPO2_MSG_ALG_NOT_OPEN:
                /*debug_printf("Algorithm is not initialized. \n"); */
                break;

            case SPO2_MSG_ALG_REOPEN:
                /*debug_printf("Algorithm is re initialized. \n"); */
                break;

            case SPO2_MSG_ALG_NOT_SUPPORT:
                /*debug_printf("Algorithm is not support. \n"); */
                break;

            default:
                /*debug_printf("Algorithm unhandle error = %d \n", ret_value); */
                break;
        }
    }

#endif
    return true;
}

void spo2_algorithm_close(void)
{
#if defined(ENABLE_PXI_ALG_SPO2)
    if (_state.pxialg_has_init) {
        _state.pxialg_data.frame_count = 0;
        _state.pxialg_has_init = false;
        need_log_header = true;
        PxiAlg_Close();
        data_buf_count = 0;
        data_buf_count_spo2_alg = 0;
        data_buf_count = 0;

        alg_cal_en = 0;
/*        mySPO2_ReadyFlag_out    = 0 ; */
        SpO2_Close();

        free(_state.pxialg_buffer_spo2);
        free(_state.pxialg_buffer_hr);
        myHR = 0.0f;
        mySpO2 = 0.0f;
        mySPO2_ReadyFlag = 0.0f;
        hr_grader = 0.0f;
        trust_flag = 0.0f;
        MEMS_RMS = 0.0f;
        no_value_reason = 0;
        time_accu = 0;
        SignalPeriodicity = 0.0f;
        spo2_time_out_flag = 0;
        spo2_Optimize_Enable_flag = 0;

        LOG_PRINT("spo2_algorithm_close\n");
    }
#endif // ENABLE_PXI_ALG_SPO2
}

void spo2_algorithm_init(void)
{
#if defined(ENABLE_PXI_ALG_SPO2)
    spo2_algorithm_close();
    memset(&_state, 0, sizeof(_state));
    _state.last_report_time = sensor_get_ms();
    LOG_PRINT("_state.last_report_time = %llu \n", _state.last_report_time);
    need_log_header = true;
#endif // ENABLE_PXI_ALG_SPO2
}
