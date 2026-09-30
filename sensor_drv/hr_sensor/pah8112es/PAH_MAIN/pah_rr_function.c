/* gsensor */
/*#include "accelerometer.h" */

/* platform support */
/*#include "system_clock.h" */

/*#include "debug_log.h" */

/* C library */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>

/* pah8112_Driver */
#include "../PAH8112/pah_comm.h"
#include "../PAH8112/pah_driver_types.h"
#include "../PAH8112/pah_driver.h"
#include "pah8series_config.h"

/* RR algorithm */
#include "../PxiAlg/RR/V13_21/pxialg_rr.h"

#ifdef USE_HR_SENSOR_PAH8112
/*============================================================================
   STATIC VARIABLES
   ============================================================================*/
static bool need_log_header = true;
static main_state_s _state;
static pah_flags_s flags;

static uint32_t Expo_time_backup[3] = { 0 };
static uint8_t LEDDAC_backup[3] = { 0 };
int before_RR = 0;
float before_Reliability = 0;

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
static void report_fifo_data_rr(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched);
static bool rr_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num);      /*V2.5 */
static bool rr_algorithm_calculate(pah8series_data_t *pxialg_data, uint32_t ch_num);
static bool run_rr_pxialg(const pah8series_data_t *pxialg_data);
static void rr_algorithm_close(void);

static void Error_Handler(void);

static PAH8112esResult pah8112es_result;

void set_pah8112es_rr_result(int rr)
{
    pah8112es_result.pah8112es_rr_result = rr;
}

void get_pah8112es_rr_result(PAH8112esResult *result)
{
    if (result == NULL) {
        return;
    }

    result->pah8112es_rr_result = pah8112es_result.pah8112es_rr_result;
}

int pah8series_ppg_dri_RR_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_dri;
        flags.alg_mode = pah_alg_mode_RR;
        if (!pah_init_with_flags(&flags)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_init_with_flags() fail. \n");
            Error_Handler();

            return IOT_ERR_S_FAILURE;
        }
    }

    return IOT_ERR_SUCCESS;
}

void pah8series_ppg_polling_RR_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_polling;
        flags.alg_mode = pah_alg_mode_RR;
        if (!pah_init_with_flags(&flags)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_init_with_flags() fail. \n");
            Error_Handler();
        }
    }
}

void pah8series_ppg_RR_start(void)
{
#if defined(Touch_Detect_Green_Led)
    Set_Touch_Detect_TH(1024, 1024);
    /*  (  Touch_Th_Hi ,  Touch_Th_Lo ) //customer can set Touch_th by Using Condition */
#endif
#if defined(PPG_MODE_ONLY) || defined(ALWAYS_TOUCH)
    start_healthcare_ppg();
#else
    start_healthcare_touch_only();
#endif
    _state.status = main_status_start_healthcare;
}

/*V2.5 */
void pah8series_ppg_RR_stop(void)
{
/* log */
    log_pah8series_no_touch();
    _state.alg_status = alg_status_close;
    _state.Tuning = 0;

    stop_healthcare();
    _state.status = main_status_idle;
}

/*V2.5 */
void pah8series_ppg_dri_RR_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp)
{
    (void)has_interrupt_button;
    pah_ret ret = pah_err_unknown;

    if (_state.status == main_status_start_healthcare) {
        if (*has_interrupt_pah) {
            *has_interrupt_pah = false;
            /*V2.51 */
            if (_state.alg_status == alg_status_process) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "Fatal error. Algo is not completed.\n");
                Error_Handler();
            }
            ret = pah_task();
            if (ret == pah_success) {

                if (pah_is_ppg_mode()) {
                    uint8_t ppg_mode_flag = 0;
#if defined(PPG_MODE_ONLY) || defined(ALWAYS_TOUCH)
                    ppg_mode_flag = 1;
#endif
                    bool is_touched = pah_is_touched();
#ifdef ALWAYS_TOUCH
                    is_touched = 1;
#endif
                    if (is_touched || ppg_mode_flag) {
                        uint8_t *fifo_data = pah_get_fifo_data();
                        uint32_t fifo_data_num_per_ch = pah_fifo_data_num_per_ch();
                        uint32_t fifo_ch_num = pah_get_fifo_ch_num();
                        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "*interrupt_pah_timestamp == %lld\n", *interrupt_pah_timestamp);
                        report_fifo_data_rr(*interrupt_pah_timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);
                    }
                    else {
                        /* log */
                        log_pah8series_no_touch();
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
#if 0 /* unused */
        if (*has_interrupt_button) {
            *has_interrupt_button = false;
            pah8series_ppg_RR_stop();
        }
#endif
    }
    else if (_state.status == main_status_idle) {
#if 0 /* unused */
        if (*has_interrupt_button) {
            *has_interrupt_button = false;

            pah8series_ppg_RR_start();
        }
#endif
    }
}

/*V2.5 */
void pah8series_ppg_polling_RR_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button)
{
    (void)has_interrupt_button;
    pah_ret ret = pah_err_unknown;

    /* unused */
    if (*has_interrupt_pah) {
        *has_interrupt_pah = false;
    }

    if (_state.status == main_status_start_healthcare) {
        /*V2.51 */
        if (_state.alg_status == alg_status_process) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "Fatal error. Algo is not completed.\n");
            Error_Handler();
        }
        ret = pah_task();
        if (ret == pah_success) {
            if (pah_is_ppg_mode()) {

                uint8_t ppg_mode_flag = 0;
#if defined(PPG_MODE_ONLY) || defined(ALWAYS_TOUCH)
                ppg_mode_flag = 1;
#endif
                bool is_touched = pah_is_touched();
#ifdef ALWAYS_TOUCH
                is_touched = 1;
#endif
                if (is_touched || ppg_mode_flag) {
                    uint32_t timestamp = sensor_get_ms();
                    uint8_t *fifo_data = pah_get_fifo_data();
                    uint32_t fifo_data_num_per_ch = pah_fifo_data_num_per_ch();
                    uint32_t fifo_ch_num = pah_get_fifo_ch_num();
                    /*bool is_touched = pah_is_touched(); */

                    report_fifo_data_rr(timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);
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
#if 0 /* unused */
        if (*has_interrupt_button) {
            *has_interrupt_button = false;
            pah8series_ppg_RR_stop();
        }
#endif
    }
    else if (_state.status == main_status_idle) {
#if 0 /* unused */
        if (*has_interrupt_button) {
            *has_interrupt_button = false;

            pah8series_ppg_RR_start();
        }
#endif
    }
}

/*V2.5 */
void rr_alg_task(void)
{
    switch (_state.alg_status) {
        case alg_status_process:
        {
            rr_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
            _state.alg_status = alg_status_idle;
        }
        break;

        case alg_status_close:
        {
            rr_algorithm_close();
            _state.alg_status = alg_status_idle;
        }
        break;

        case alg_status_idle:
        {}
        break;

        default:
            break;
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
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "PPG CH#, %d, %d, %d, %d, %d\n", ch_num, pah8112_setting_version(), 0, ir_ch_num, g_sensor_mode);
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
static void report_fifo_data_rr(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched)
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
    if (_state.Tuning) {
        pah_do_timing_tuning(_state.pxialg_data.time, _state.pxialg_data.nf_ppg_per_channel, 50.0f);
    }
    _state.Tuning = 1;
#endif
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "_state.pxialg_data.time == %d\n", _state.pxialg_data.time);

    pah8112_ae_info_read(_state.Expo_time, _state.LEDDAC, &_state.Touch_data);
    _state.alg_status = alg_status_process;
}

static bool rr_algorithm_calculate(pah8series_data_t *pxialg_data, uint32_t ch_num)
{
    (void)ch_num;
    bool has_updated = false;

#if defined(ENABLE_PXI_ALG_RR)
    /* Algorithm support only data length >= 10 */
    if (pxialg_data->nf_ppg_per_channel < 10) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "rr_algorithm_calculate(). fifo_data_num_per_ch = %d, is not enough to run algorithm \n", pxialg_data->nf_ppg_per_channel);
        return false;
    }
    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {
        int RR_Memory_Size = RR8002_Memory_Size();
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "RR8002_Version = %d RR_Memory_Size = %d \n", RR8002_Version(), RR_Memory_Size);
        /*_state.pxialg_buffer = (void*)SENSOR_MALLOC(size); */
#ifdef _ALGO_NON_USE_HEAP_SIZE
        /*ASSERT(sizeof(pah_alg_buffer)>=pxialg_open_size); */
        if (sizeof(pah_alg_buffer) >= RR_Memory_Size) {
            memset(pah_alg_buffer, 0x00, sizeof(pah_alg_buffer));
            _state.pxialg_buffer = pah_alg_buffer;
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "RR_buffer_size_not enough \n");
            return false;
        }

#else
        _state.pxialg_buffer = (uint8_t *)SENSOR_MALLOC(RR_Memory_Size);

        if (!_state.pxialg_buffer) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "RR_buffer_size_not enough \n");
            return false;
        }

#endif
        RR8002_Open_Mem(_state.pxialg_buffer, 20, 20);
        /*RR8002_Open(20, 20); */

        _state.pxialg_has_init = true;
    }
    /* Calculate RR */
    run_rr_pxialg(pxialg_data);

#endif // ENABLE_PXI_ALG_RR

    return has_updated;
}

static bool run_rr_pxialg(const pah8series_data_t *pxialg_data)
{

    int i = 0;

    uint32_t *ppg_data = (uint32_t *)pxialg_data->ppg_data;
    int16_t *mems_data = pxialg_data->mems_data;
    /*int data_num = pxialg_data->nf_ppg_channel * pxialg_data->nf_ppg_per_channel; */
    /*uint32_t duration = pxialg_data->time; */
    int nf_ppg_channel = pxialg_data->nf_ppg_channel;
    int nf_ppg_per_channel = pxialg_data->nf_ppg_per_channel;
    int nf_mems = pxialg_data->nf_mems;
    float green = 0, ir = 0;

    float Mems_data_buf[3 * 30];
    float RAW_DATA_CH1[30];
    float RAW_DATA_CH2[30];
    float RAW_DATA_IR0[30];
    /*float raw_data = 0.0f; */
    /*int hr_avg = 0; */
    int RR = 0;
    float Reliability = 0;
    /*int qq_time_1=0; */
    /*int qq_time_2=0; */
    uint32_t green_index = 0, ir_index = 0;

    if (nf_ppg_channel == 2) {
        ir_index = 0;
        green_index = 1;
    }
    else if (nf_ppg_channel == 1) {
        ir_index = 0;
        green_index = 0;
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "Not support ppg_ch_num = %d \n", nf_ppg_channel);
        return 0;
    }

    for (i = 0; i < nf_ppg_per_channel; ++i) {
        ir = (float)ppg_data[i * nf_ppg_channel + ir_index];
        green = (float)ppg_data[i * nf_ppg_channel + green_index];
        RAW_DATA_CH1[i] = green;
        RAW_DATA_CH2[i] = ir;
        RAW_DATA_IR0[i] = 0;
    }
    for (i = 0; i < nf_mems; ++i) {
        Mems_data_buf[i * 3] = (float)mems_data[i * 3];
        Mems_data_buf[i * 3 + 1] = (float)mems_data[i * 3 + 1];
        Mems_data_buf[i * 3 + 2] = (float)mems_data[i * 3 + 2];
    }

    /*//RR///////////////////////////////////////// */
    RR8002_Process(RAW_DATA_CH1, RAW_DATA_CH2, RAW_DATA_IR0, Mems_data_buf, &RR, &Reliability, nf_ppg_per_channel, nf_mems, _state.pxialg_buffer);

    /*if(Reliability != 0) */
    /*{ */
    /*1st entrance */
    /*i = 1240 */
    /*RR = 14 */
    /*Reliability = 1.0 */
    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "RR = %d, %f\n", RR, Reliability); */

    /*} */
    if (Reliability != 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "RR = %d  Reliability = "LOG_FLOAT_MARKER " \n", RR, LOG_FLOAT(Reliability));
        before_RR = RR;
        before_Reliability = Reliability;
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "RR = %d  Reliability = "LOG_FLOAT_MARKER " \n", before_RR, LOG_FLOAT(before_Reliability));
    }
    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%d, %f\n", RR, Reliability); */

    set_pah8112es_rr_result(RR);

    return true;
}

static void rr_algorithm_close(void)
{
#if defined(ENABLE_PXI_ALG_RR)

    RR8002_Close();
    if (_state.pxialg_buffer) {
#ifndef _ALGO_NON_USE_HEAP_SIZE
        SENSOR_FREE(_state.pxialg_buffer);
        _state.pxialg_buffer = NULL;
#endif
        /*      SENSOR_FREE(_state.pxialg_buffer); */
    }
    _state.pxialg_has_init = 0;
#endif // ENABLE_PXI_ALG_RR
}

#if defined(PPG_MODE_ONLY) || defined(ALWAYS_TOUCH)
static void start_healthcare_ppg(void)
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

static void start_healthcare_ppg_touch(void)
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

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "INFO, %d, %d, %d, %d, %d, %d, ", Expo_time[0], Expo_time[1], Expo_time[2], LEDDAC[0], LEDDAC[1], LEDDAC[2]);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "VAR " LOG_FLOAT_MARKER ", Tuning %d, T_Data %d, \n", LOG_FLOAT(VAR_MAX), Tuning, Touch_data);
}

/*V2.5 */
static bool rr_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num)
{
    (void)pxialg_data;
    /* log header */
    if (need_log_header) {
        need_log_header = false;
        log_pah8series_data_header(ch_num, PPG_IR_CH_NUM, ALG_GSENSOR_MODE);
    }
    pah8112_ae_info_check(&_state.pxialg_data, _state.Tuning);
    /* log */
    log_pah8series_data(&_state.pxialg_data);
    /* hrv */
    if (_state.pxialg_data.touch_flag) {
        rr_algorithm_calculate(&_state.pxialg_data, ch_num);
    }
    return true;
}

static void Error_Handler(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "GOT ERROR !!! \n");
//    while (1) {
//    }
}

#endif
