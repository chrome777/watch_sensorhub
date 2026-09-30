/* gsensor */
/*#include "accelerometer.h" */

/* platform support */
/*#include "system_clock.h" */

/*#include "log_printf.h" */

/* C library */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include <math.h>
#include "pah_spo2_function.h"

/* pah8112_Driver */
#include "pah8series_config.h"
#include "pah_driver_types.h"
#include "pah_driver.h"
#include "pah_comm.h"
#include "pah_8112_internal.h"

/* HR algorithm */
#include "pxialg.h"
/* spo2 algorithm */
#include "pxialg_spo2.h"

#ifdef USE_HR_SENSOR_PAH8112

typedef struct {
    void *pBuffer;
    void *hr_pBuffer;
} pxialg_spo2_state;

typedef struct {
    uint8_t HRD_Data[13];
    float MEMS_Data[3];
}ppg_mems_data_t;

/*============================================================================
   STATIC VARIABLES
   ============================================================================*/
static main_state_s _state;
static pah_flags_s flags;
static pxialg_spo2_state _spo2_state;
pah8series_data_t pxialg_data_spo2_hr;

ppg_mems_data_t ppg_mems_data;
static uint8_t Frame_Cnt = 0;

float HR_temp = 0.0f;

int time_accu = 0;

int8_t alg_ch[2] = { 0, 1 };

static SpO2_mems_t mems_data_raw[PPG_BUF_MAX_SPO2];         /*add item */
/*V2.5 */
#ifdef Timing_Tuning
/*static uint32_t last_report_time=0; */
static uint32_t timing_tuning_time = 0;
static uint32_t timing_tuning_num = 0;
#endif
static uint8_t alg_cal_en = 0;

static uint32_t data_buf_count_spo2_alg = 0;
static uint32_t data_buf_num = 0;

static bool need_log_header = true;

static float myHR = 0.0f;
static float mySpO2 = 0.0f;

/* add for new flow */
float spo2_array[31] = { 0.0f };
int count = 0;

static uint32_t Expo_time_backup[3] = { 0 };
static uint8_t LEDDAC_backup[3] = { 0 };

static float hr_grader = 0.0f;
static uint8_t mySPO2_ReadyFlag = 0;

/*============================================================================
   STATIC FUNCTION PROTOTYPES
   ============================================================================*/
#if defined(PPG_MODE_ONLY) || defined(ALWAYS_TOUCH)
static void start_healthcare_ppg(void);
#endif
static void start_healthcare_ppg_touch(void);
static void start_healthcare_touch_only(void);
static void stop_healthcare(void);
static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode);
static void log_pah8series_data(const pah8series_data_t *data);
static void log_pah8series_no_touch(void);
static void pah8112_ae_info_check(pah8series_data_t *pxialg_data, bool Tuning);         /*V2.5 */
static void report_fifo_data_spo2(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched);
static bool spo2_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num);    /*V2.5 */
static bool spo2_algorithm_calculate_v2(pah8series_data_t *pxialg_data);
static void spo2_algorithm_close(void);
static void Error_Handler(void);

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
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%d = "LOG_FLOAT_MARKER "   \n", s, LOG_FLOAT(f));
}

int pah8series_ppg_dri_SPO2_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_dri;
        flags.alg_mode = pah_alg_mode_SPO2;
        if (!pah_init_with_flags(&flags)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_init_with_flags() fail. \n");
            Error_Handler();

            return IOT_ERR_S_FAILURE;
        }

        return IOT_ERR_SUCCESS;
    }
}

void pah8series_ppg_polling_SPO2_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_polling;
        flags.alg_mode = pah_alg_mode_SPO2;
        if (!pah_init_with_flags(&flags)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_init_with_flags() fail. \n");
            Error_Handler();
        }
    }
}

void pah8series_ppg_SPO2_start(void)
{
#if defined(PPG_MODE_ONLY)
    start_healthcare_ppg();
#else
    start_healthcare_touch_only();
#endif
    _state.status = main_status_start_healthcare;
    _state.pxialg_has_init = false;
}

/*V2.5 */
void pah8series_ppg_SPO2_stop(void)
{
    /* log */
    log_pah8series_no_touch();
    _state.alg_status = alg_status_close;
    _state.Tuning = 0;
    stop_healthcare();
    _state.status = main_status_idle;
}

/*V2.5 */
void spo2_alg_task(pah_ppg_data_t *ppg_data)
{
    switch (_state.alg_status) {
        case alg_status_process:
        {
            report_ppg_data_to_algo(ppg_data, &_state, 50.0f);
            spo2_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
            _state.alg_status = alg_status_idle;
        }
        break;

        case alg_status_close:
        {
            spo2_algorithm_close();
            _state.alg_status = alg_status_idle;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "alg_status_close. \n");
        }
        break;

        case alg_status_idle:
        {}
        break;

        default:
            break;
    }
}

/*V2.5 */
void pah8series_read_task_spo2_dri(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp, pah_ppg_data_t *ppg_data)
{
    (void)has_interrupt_button;
    pah_ret ret = pah_err_unknown;
    if (_state.status == main_status_start_healthcare) {
        if (*has_interrupt_pah) {
            *has_interrupt_pah = false;

            ret = pah_task();
            if (ret == pah_success) {

                if (pah_is_ppg_mode()) {
                    uint8_t ppg_mode_flag = 0;
#ifdef PPG_MODE_ONLY
                    ppg_mode_flag = 1;
#endif
                    bool is_touched = pah_is_touched();
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Touch or not = %d \n", is_touched);
                    if (is_touched || ppg_mode_flag) {
                        /*uint32_t timestamp = sensor_get_ms(); */
                        uint8_t *fifo_data = pah_get_fifo_data();
                        uint32_t fifo_data_num_per_ch = pah_fifo_data_num_per_ch();
                        uint32_t fifo_ch_num = pah_get_fifo_ch_num();
                        bool is_touched = pah_is_touched();
                        /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "\n*interrupt_pah_timestamp == %d\n",*interrupt_pah_timestamp); */
                        pah_get_original_data(ppg_data, *interrupt_pah_timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);

                        _state.alg_status = alg_status_process;
                    }
                    else {
                        /* log */
                        log_pah8series_no_touch();
                        /*V2.5 */
                        _state.alg_status = alg_status_close;
                        _state.Tuning = 0;
                        start_healthcare_touch_only();
                    }
                }
                else if (pah_touch_mode == pah_query_mode()) {
                    if (pah_is_touched()) {
                        start_healthcare_ppg_touch();
                    }
                }
            }
            else if (ret == pah_pending) {
                /* ignore */
            }
            else {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_task fail, ret = %d \n", ret);
                Error_Handler();
            }
        }
    }
    else if (_state.status == main_status_idle) {}
}

/*V2.5 */
void pah8series_read_task_spo2_polling(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button)
{
    (void)has_interrupt_button;
    /* unused */
    pah_ret ret = pah_err_unknown;
    if (*has_interrupt_pah) {
        *has_interrupt_pah = false;
    }

    if (_state.status == main_status_start_healthcare) {
        ret = pah_task();
        if (ret == pah_success) {
            if (pah_is_ppg_mode()) {

                uint8_t ppg_mode_flag = 0;
#ifdef PPG_MODE_ONLY
                ppg_mode_flag = 1;
#endif
                bool is_touched = pah_is_touched();
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Touch or not = %d \n", is_touched);
                if (is_touched || ppg_mode_flag) {
                    uint32_t timestamp = sensor_get_ms();
                    uint8_t *fifo_data = pah_get_fifo_data();
                    uint32_t fifo_data_num_per_ch = pah_fifo_data_num_per_ch();
                    uint32_t fifo_ch_num = pah_get_fifo_ch_num();
                    /*bool is_touched = pah_is_touched(); */
                    report_fifo_data_spo2(timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);
                }
                else {
                    /* log */
                    log_pah8series_no_touch();
                    /*V2.5 */
                    _state.alg_status = alg_status_close;
                    _state.Tuning = 0;
                    start_healthcare_touch_only();
                }
            }
            else if (pah_touch_mode == pah_query_mode()) {
                if (pah_is_touched()) {
                    start_healthcare_ppg_touch();
                }
            }
        }
        else if (ret == pah_pending) {
            /* ignore */
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_task fail, ret = %d \n", ret);
            Error_Handler();
        }
    }
    else if (_state.status == main_status_idle) {}
}

/*V2.5 */
static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode)
{
    /*log pah8series data header */
    /* (1)Using total channel numbers; */
    /* (2)reserved; */
    /* (3)reserved; */
    /* (4)IR channel number; */
    /* (5)MEMS mode 0:2G, 1:4G, 2:8G */
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "PPG CH#, %d, %d, %d, %d, %d\n", ch_num, pah8112_setting_version_SPO2(), 0, ir_ch_num, g_sensor_mode);
}

static void log_pah8series_data(const pah8series_data_t *pxialg_data)
{
    int i = 0;
    uint32_t *ppg_data = (uint32_t *)pxialg_data->ppg_data;
    int16_t *mems_data = pxialg_data->mems_data;
    int data_num = pxialg_data->nf_ppg_channel * pxialg_data->nf_ppg_per_channel;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Frame Count, %d \n", pxialg_data->frame_count);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Time, %d \n", pxialg_data->time);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "PPG, %d, %d, ", pxialg_data->touch_flag, data_num);
    for (i = 0; i < data_num; ++i) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%d, ", *ppg_data);
        ppg_data++;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "\n");
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "MEMS, %d, ", pxialg_data->nf_mems);
    for (i = 0; i < (int)pxialg_data->nf_mems * 3; ++i) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%d, ", *mems_data);
        mems_data++;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "\n");
}

static void log_pah8series_no_touch(void)
{
    static const int DUMMY_PPG_DATA_NUM = 20;
    static const int DUMMY_PPG_CH_NUM = 2;
    int i = 0;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Frame Count, 0 \n");
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Time, %d \n", DUMMY_PPG_DATA_NUM * 50); /* 20Hz = 50ms */
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "PPG, 0, %d, ", DUMMY_PPG_DATA_NUM * DUMMY_PPG_CH_NUM);
    for (i = 0; i < DUMMY_PPG_DATA_NUM * DUMMY_PPG_CH_NUM; i++) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "0, ");
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "\n");
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "MEMS, %d, ", DUMMY_PPG_DATA_NUM);
    for (i = 0; i < DUMMY_PPG_DATA_NUM * 3; ++i) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "0, ");
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "\n");
}

/*V2.5 */
static void report_fifo_data_spo2(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched)
{
    /* gsensor */
#if defined(ENABLE_MEMS_ZERO)
    _state.pxialg_data.mems_data = _state.mems_data;
    _state.pxialg_data.nf_mems = fifo_data_num_per_ch;
#else
    accelerometer_get_fifo(&_state.pxialg_data.mems_data, &_state.pxialg_data.nf_mems);
#endif // ENABLE_MEMS_ZERO

    _state.pxialg_data.touch_flag = is_touched ? 1 : 0;
    _state.pxialg_data.time = (uint32_t)(timestamp - _state.last_report_time);
    _state.pxialg_data.ppg_data = (int32_t *)fifo_data;
    _state.pxialg_data.nf_ppg_channel = ch_num;
    _state.pxialg_data.nf_ppg_per_channel = fifo_data_num_per_ch;
    ++_state.pxialg_data.frame_count;

    _state.last_report_time = timestamp;
#ifdef Timing_Tuning
    timing_tuning_num = timing_tuning_num + _state.pxialg_data.nf_ppg_per_channel;
    timing_tuning_time = timing_tuning_time + _state.pxialg_data.time;
    if ((_state.Tuning) && (timing_tuning_num > 100)) {
        pah_do_timing_tuning(timing_tuning_time, timing_tuning_num, 40.0f);
        timing_tuning_num = 0;
        timing_tuning_time = 0;
    }
    _state.Tuning = 1;
#endif
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "_state.pxialg_data.time == %d\n", _state.pxialg_data.time);

    pah8112_ae_info_read(_state.Expo_time, _state.LEDDAC, &_state.Touch_data);
    _state.alg_status = alg_status_process;
}

/*V2.5 */
static bool spo2_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num)
{
    (void)pxialg_data;
    /* log header */
    if (need_log_header) {
        need_log_header = false;
        log_pah8series_data_header(ch_num, PPG_IR_CH_NUM, ALG_GSENSOR_MODE);
    }
    pah8112_ae_info_check(&_state.pxialg_data, _state.Tuning);

    log_pah8series_data(&_state.pxialg_data);

    data_buf_count_spo2_alg += _state.pxialg_data.nf_ppg_per_channel;

    alg_cal_en = 1;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "data_buf_count_spo2_alg = %d  \n", data_buf_count_spo2_alg);

    return true;
}

bool spo2_algorithm_calculate_run(void)
{
    bool ret = false;

    if (alg_cal_en == 1) {
        alg_cal_en = 0;
        data_buf_num = data_buf_count_spo2_alg;

        uint32_t qq1 = sensor_get_ms();
        ret = spo2_algorithm_calculate_v2(&_state.pxialg_data);
        uint32_t qq2 = sensor_get_ms();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Cal time = %d data_buf_num = %d  \n", qq2 - qq1, data_buf_num);
    }

    return ret;
}

uint8_t Frame_Cnt_buf;

static bool spo2_algorithm_calculate_v2(pah8series_data_t *pxialg_data)
{

    uint8_t ready_flag = 0;
    int i;
    float correlation = 0.0f;
    float trust_flag = 0.0f;
    float MEMS_RMS = 0.0f;
/*    float   temp             =0.0f; */
/*    uint8_t mySpO2_ReadyFlag =0   ; */
    uint8_t no_value_reason = 0;
    float SignalPeriodicity = 0.0f;

    (void)ready_flag;
#if defined(ENABLE_PXI_ALG_SPO2)
    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {

        int version = 0;
        uint32_t buffer_size = 0;

        memset(&_spo2_state, 0, sizeof(_spo2_state));

        version = SpO2_Version();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "SpO2_Version = %d \r\n", version);

        buffer_size = SpO2_OpenSize();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "SpO2_Open buffer_size = %d \n", buffer_size);

#ifdef _ALGO_NON_USE_HEAP_SIZE

        if (sizeof(pah_alg_buffer) >= buffer_size) {
            memset(pah_alg_buffer, 0x00, sizeof(pah_alg_buffer));
            _spo2_state.pBuffer = pah_alg_buffer;
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "SpO2_buffer_size_not enough \n");
            return false;
        }
#else
        _spo2_state.pBuffer = SENSOR_MALLOC(buffer_size);
        if (!_spo2_state.pBuffer) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "SpO2_buffer_size_not enough \n");
            return false;
        }
#endif

        if (SpO2_Open(_spo2_state.pBuffer) != SPO2_MSG_SUCCESS) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "SpO2_algorithm_open_fail \n");
            return false;
        }

        SpO2_SetChMapping(alg_ch, 2);
        SpO2_SetInputRatioHighBound(94.0f);
        SpO2_SetInputRatioLowBound(87.0f);
        SpO2_SetInputModelScale(0.50f);

        SpO2_SetInputCoefHigh0(-36877.85546875f);
        SpO2_SetInputCoefHigh1(1135.91394042969f);
        SpO2_SetInputCoefHigh2(-11.6429319381714f);
        SpO2_SetInputCoefHigh3(0.0398150011897087f);

        SpO2_SetInputCoefMid0(-1430.70520019531f);
        SpO2_SetInputCoefMid1(50.1599006652832f);
        SpO2_SetInputCoefMid2(-0.567422986030579f);
        SpO2_SetInputCoefMid3(0.00219199992716312f);

        SpO2_SetInputCoefLow0(-8.19796657562256f);
        SpO2_SetInputCoefLow1(1.74200701713562f);
        SpO2_SetInputCoefLow2(-0.0173850003629923f);
        SpO2_SetInputCoefLow3(0.000105999999505002f);

        SpO2_SetIIRFilterRatio(0.5f);
        SpO2_SetInputCorrelationTh(0.850000078678131f);
        SpO2_SetInputRatioLow(0.05f);

        SpO2_SetInputFlagCheckHr(1);
        SpO2_SetMotionDetectionLevel(2.0f);
        SpO2_Set_Update_Sec(1);

        SpO2_Set_Init_Low_SpO2_Constrain(0.0);
        SpO2_SetOutputHighBound(100.0f);
        SpO2_SetOutputLowBound(60.0f);
        SpO2_Set_Keep_Init_SpO2_Bound(95.0f);
        SpO2_Set_Keep_Init_SpO2_Count_Th(18.0f);
        SpO2_Set_SpO2_Bias_Value(0.5f);
        SpO2_Set_SpO2_Outlier_Smooth_Coef(5.5f);
        SpO2_Set_SpO2_Decrease_Coef(0.5f);
        SpO2_SetSkipDataLen(25);

        SpO2_Set_Flag_Hold_Breathe_Mode(0);
        SpO2_Set_Input_Correlation_Th2(0.85000f);
        SpO2_Set_Correlation_Th2_Count(30.0f);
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
        SpO2_Set_Signal_Periodicity_Th(0.50f);

        /* static  Hr */
        version = PxiAlg_Version();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "HR_Version = %d \r\n", version);

        uint32_t Query_Mem_Size = PxiAlg_Query_Mem_Size();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "HR_Mem_Size = %d \r\n", Query_Mem_Size);

#ifdef _ALGO_NON_USE_HEAP_SIZE

        if (sizeof(pah_alg_buffer) >= (buffer_size + Query_Mem_Size + 16)) {
            /*memset(pah_alg_buffer,0x00,sizeof(pah_alg_buffer)); */
            _spo2_state.hr_pBuffer = &pah_alg_buffer[(buffer_size + 16) / 4];
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "SpO2_buffer_size_not enough \n");
            return false;
        }
#else
        _spo2_state.hr_pBuffer = SENSOR_MALLOC(Query_Mem_Size);
        if (!_spo2_state.hr_pBuffer) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "SpO2_buffer_size_not enough \n");
            return false;
        }
#endif

        PxiAlg_Open_Mem(_spo2_state.hr_pBuffer);

        PxiAlg_SetQualityThreshold(0.35f);
        PxiAlg_SetHRSmoothWeight(0.9f);
        PxiAlg_SetProcWindow(5.0f, 5.0f);
        PxiAlg_SetTimeoutLength(30.0f);
        PxiAlg_SetMemsScale(0);         /*MEMS 2/4/8/16G : 0/1/2/3 */
        PxiAlg_SetSkipSampleNum(10);
        PxiAlg_SetMemsScaleBase(1, 0);  /*MEMS 2/4/8/16G : 0/1/2/3 */
        PxiAlg_SetForceOutputLink(15, 90, 60, 1, 0.9f);
        PxiAlg_SetNormalOutput(200, 40, 1);
        PxiAlg_SetForceRipple(3, 1);
        /*PxiAlg_SetForceOutput(30, 120, 45); */
        /*PxiAlg_SetForceOutputTime(10); */
        PxiAlg_SetPackage(0, 1);
        Frame_Cnt_buf = Frame_Cnt;
        time_accu = 0;
        memset(spo2_array, 0, sizeof(*spo2_array));
        count = 0;

        _state.pxialg_has_init = true;
    }

    int ret_value = 0;

    ret_value = PxiAlg_Entrance(pxialg_data);

    if (PxiAlg_GetHrUpdateFlag()) {
        PxiAlg_HrGet(&myHR);
        ready_flag = PxiAlg_GetReadyFlag();
        PxiAlg_GetSigGrade(&hr_grader);
    }

    for (i = 0; i < (int)pxialg_data->nf_mems; i++) {
        mems_data_raw[i].data[0] = _state.pxialg_data.mems_data[i * 3];
        mems_data_raw[i].data[1] = _state.pxialg_data.mems_data[i * 3 + 1];
        mems_data_raw[i].data[2] = _state.pxialg_data.mems_data[i * 3 + 2];
    }

    SpO2_SetHrValue(myHR);
    SpO2_SetMems(mems_data_raw, pxialg_data->nf_mems);
    /*        uint32_t time_s = sensor_get_ms(); */
    /*ret_value = SpO2_Process(1, NF_PPG_CHANNEL, pxialg_data.ppg_data, pxialg_data.nf_ppg_per_channel,pxialg_data.time ); */
    ret_value = SpO2_Process(pxialg_data->touch_flag, pxialg_data->nf_ppg_channel, (int *)pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel, pxialg_data->time);

    uint32_t time_e = sensor_get_ms();
    (void)time_e;
    /*        uint32_t time_diff=time_e-time_s; */
    /*        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "process-time = %d \n",time_diff); */

    SpO2_GetSpO2(&mySpO2);
    SpO2_GetReadyFlag(&mySPO2_ReadyFlag);
    SpO2_info_t _spo2_detect_item;
    SpO2_GetInfo(&_spo2_detect_item);
    correlation = _spo2_detect_item.Noise;
    trust_flag = _spo2_detect_item.Output[3];
    no_value_reason = _spo2_detect_item.Output[4];
    SpO2_GetPeriodicity(&SignalPeriodicity);
    MEMS_RMS = _spo2_detect_item.RMS;

#if defined(Optimize_SPO2_flow)
    time_accu = time_accu + pxialg_data->time;
#endif
    if (ret_value == 0 && (data_buf_count_spo2_alg >= 25)) {
        data_buf_count_spo2_alg = data_buf_count_spo2_alg - 25;
        if (mySPO2_ReadyFlag > 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "myHR = "LOG_FLOAT_MARKER " ", LOG_FLOAT(myHR));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",grade = "LOG_FLOAT_MARKER " ", LOG_FLOAT(hr_grader));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",spo2 = "LOG_FLOAT_MARKER " ", LOG_FLOAT(mySpO2));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",correlation = "LOG_FLOAT_MARKER " ", LOG_FLOAT(correlation));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",trust_flag = "LOG_FLOAT_MARKER " ", LOG_FLOAT(trust_flag));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ", SignalPeriodicity = "LOG_FLOAT_MARKER " ", LOG_FLOAT(SignalPeriodicity));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",MEMS_RMS = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(MEMS_RMS));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",reason = %d \n", no_value_reason);
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "myHR = "LOG_FLOAT_MARKER " ", LOG_FLOAT(myHR));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",grade = "LOG_FLOAT_MARKER " ", LOG_FLOAT(hr_grader));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",spo2 = "LOG_FLOAT_MARKER " ", LOG_FLOAT(mySpO2));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",correlation = "LOG_FLOAT_MARKER " ", LOG_FLOAT(correlation));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",trust_flag = "LOG_FLOAT_MARKER " ", LOG_FLOAT(trust_flag));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ", SignalPeriodicity = "LOG_FLOAT_MARKER " ", LOG_FLOAT(SignalPeriodicity));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",MEMS_RMS = "LOG_FLOAT_MARKER "  ", LOG_FLOAT(MEMS_RMS));
            /*nrf_delay_ms(10); */
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, ",reason = %d \n", no_value_reason);
        }

        set_spo2_result_with_mems((uint8_t)myHR, (uint8_t)mySpO2, (uint8_t)trust_flag, (uint8_t)MEMS_RMS);

#if defined(Optimize_SPO2_flow)
        /*time_accu=time_accu+pxialg_data->time; */
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "SPO2 Test Time = %d ,count =%d\n", time_accu, count);
        if (time_accu >= 31000) {
            spo2_array[count] = mySpO2;
            count = count + 1;

            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Over_30_sec_Stop_measurement\n");
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "This_meausrement_suggest_spo2_value is");

            bubblesort(spo2_array, count);

            if (count % 2 == 0) {
                /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, " "LOG_FLOAT_MARKER" \n", LOG_FLOAT(spo2_array[count/2])); */
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, " "LOG_FLOAT_MARKER " \n", LOG_FLOAT((spo2_array[(int)(count / 2)] + spo2_array[(int)(count / 2) - 1]) / 2.0f));
            }
            else {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, " "LOG_FLOAT_MARKER " \n", LOG_FLOAT(spo2_array[(int)(count / 2)] * 1.0f));
            }

            log_pah8series_no_touch();
            spo2_algorithm_close();
            stop_healthcare();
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
        if (trust_flag > 0 && mySPO2_ReadyFlag > 0) {
            return true;
        }
    }
    else {

        switch (ret_value) {
            case SPO2_MSG_ALG_NOT_OPEN:
                /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Algorithm is not initialized. \n"); */
                break;

            case SPO2_MSG_ALG_REOPEN:
                /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Algorithm is re initialized. \n"); */
                break;

            case SPO2_MSG_ALG_NOT_SUPPORT:
                /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Algorithm is not support. \n"); */
                break;
            case SPO2_MSG_SUCCESS:
                /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Algorithm is SUCCESS. \n"); */
                break;
            default:
                /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Algorithm unhandle error = %d \n", ret_value); */
                break;
        }
    }

#endif
    return false;
}

static void spo2_algorithm_close(void)
{
#if defined(ENABLE_PXI_ALG_SPO2)
    if (_state.pxialg_has_init) {
        _state.pxialg_has_init = false;
        need_log_header = true;
        PxiAlg_Close();

        data_buf_count_spo2_alg = 0;

        Frame_Cnt = 0;
        alg_cal_en = 0;
        SpO2_Close();
#ifndef _ALGO_NON_USE_HEAP_SIZE
        SENSOR_FREE(_spo2_state.pBuffer);
        SENSOR_FREE(_spo2_state.hr_pBuffer);
#endif
        _spo2_state.pBuffer = NULL;
        _spo2_state.hr_pBuffer = NULL;
        myHR = 0.0f;
        mySpO2 = 0.0f;
        hr_grader = 0.0f;
        mySPO2_ReadyFlag = 0;
        time_accu = 0;
        memset(spo2_array, 0, sizeof(*spo2_array));
        count = 0;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "spo2_algorithm_close\n");
    }
#endif // ENABLE_PXI_ALG_SPO2
}

#if defined(PPG_MODE_ONLY) || defined(ALWAYS_TOUCH)
static void start_healthcare_ppg()
{
    /* gsensor */
#ifndef ENABLE_MEMS_ZERO
    accelerometer_start();
#endif
    /* PAH */
    if (!pah_enter_mode(pah_ppg_mode)) {
        Error_Handler();
    }

    _state.last_report_time = sensor_get_ms();
}

#endif

static void start_healthcare_ppg_touch()
{
    /* gsensor */
#ifndef ENABLE_MEMS_ZERO
    accelerometer_start();
#endif
    /* PAH */
    if (!pah_enter_mode(pah_ppg_touch_mode)) {
        Error_Handler();
    }

    _state.last_report_time = sensor_get_ms();
}

static void start_healthcare_touch_only(void)
{
    /* gsensor */
#ifndef ENABLE_MEMS_ZERO
    accelerometer_stop();
#endif

    /* PAH */
    if (!pah_enter_mode(pah_touch_mode)) {
        Error_Handler();
    }
}

static void stop_healthcare(void)
{
    /* gsensor */
#ifndef ENABLE_MEMS_ZERO
    accelerometer_stop();
#endif
    /* PAH */
    if (!pah_enter_mode(pah_stop_mode)) {
        Error_Handler();
    }
}

void spo2_algorithm_init(void)
{
#if defined(ENABLE_PXI_ALG_SPO2)
    spo2_algorithm_close();
    memset(&_state, 0, sizeof(_state));
    _state.last_report_time = sensor_get_ms();
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "_state.last_report_time = %lld \n", (unsigned long long)_state.last_report_time);
    need_log_header = true;
#endif // ENABLE_PXI_ALG_SPO2
}

/*V2.5 */
static void pah8112_ae_info_check(pah8series_data_t *pxialg_data, bool Tuning)
{
    (void)pxialg_data;
    uint8_t i;
    uint32_t MIN = 0;
    float VAR_MAX = 0;
    float AE_VAR = 0;
    uint32_t *Expo_time = _state.Expo_time;
    uint8_t *LEDDAC = _state.LEDDAC;
    uint16_t Touch_data = _state.Touch_data;

    for (i = 0; i < 3; i++) {
        if (Expo_time_backup[i] > 0) {
            MIN = (Expo_time_backup[i] >= Expo_time[i]) ? Expo_time[i] : Expo_time_backup[i];
            AE_VAR = ((float)Expo_time_backup[i] - (float)Expo_time[i]);
            AE_VAR = ((AE_VAR >= 0.0f) ? AE_VAR : AE_VAR * (-1)) / (float)MIN;
            VAR_MAX = (AE_VAR >= VAR_MAX) ? AE_VAR : VAR_MAX;
        }
        Expo_time_backup[i] = Expo_time[i];
    }
    for (i = 0; i < 3; i++) {
        if (LEDDAC_backup[i] > 0) {
            MIN = (LEDDAC_backup[i] >= LEDDAC[i]) ? LEDDAC[i] : LEDDAC_backup[i];
            AE_VAR = ((float)LEDDAC_backup[i] - (float)LEDDAC[i]);
            AE_VAR = ((AE_VAR >= 0.0f) ? AE_VAR : AE_VAR * (-1)) / (float)MIN;
            VAR_MAX = (AE_VAR >= VAR_MAX) ? AE_VAR : VAR_MAX;
        }
        LEDDAC_backup[i] = LEDDAC[i];
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "INFO, %d, %d, %d, %d, %d, %d ,", Expo_time[0], Expo_time[1], Expo_time[2], LEDDAC[0], LEDDAC[1], LEDDAC[2]);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "VAR " LOG_FLOAT_MARKER ", Tuning %d, T_Data %d, \n", LOG_FLOAT(VAR_MAX), Tuning, Touch_data);
}

static void Error_Handler(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "GOT ERROR !!! \n");
//    while (1) {
//    }
}
#endif
