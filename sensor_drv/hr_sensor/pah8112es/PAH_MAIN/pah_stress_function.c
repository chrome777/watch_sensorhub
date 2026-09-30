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
#include "pah_comm.h"
#include "pah_driver_types.h"
#include "pah_driver.h"
#include "pah8series_config.h"
#include "pah_8112_internal.h"

/* STRESS algorithm */
#include "pxialg_hrv.h"

#ifdef USE_HR_SENSOR_PAH8112

typedef struct {
    void *pBuffer;
    float collect_duration;
    uint8_t has_got_stress;
} stress_state_s;
/*============================================================================
   STATIC VARIABLES
   ============================================================================*/
static bool need_log_header = true;
static main_state_s _state;
static pah_flags_s flags;

static uint32_t Expo_time_backup[3] = { 0 };
static uint8_t LEDDAC_backup[3] = { 0 };
static uint8_t STRESS_ReadyFlag = 0;

/*============================================================================
   STATIC VARIABLES---STRESS
   ============================================================================*/

#define STRESS_ENABLE_LHR            1

#define STRESS_SAMPLING_RATE        20

static stress_state_s _stress_state;

static float duration_total = 0.0f;

static int stress_grade = 0;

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
static void report_fifo_data_stress(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched);
static bool stress_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num);  /*V2.5 */
static bool stress_algorithm_calculate(pah8series_data_t *pxialg_data, uint32_t ch_num);
static uint8_t run_stress_pxialg(uint32_t duration, const uint32_t *ppg_data, uint32_t ppg_count_per_ch, uint32_t ppg_ch_num, uint8_t touch_flag);
static void stress_algorithm_close(void);

static void Error_Handler(void);

int pah8series_ppg_dri_STRESS_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_dri;
        flags.alg_mode = pah_alg_mode_HRV;
        if (!pah_init_with_flags(&flags)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_init_with_flags() fail. \n");
            Error_Handler();

            return IOT_ERR_S_FAILURE;
        }
    }

    return IOT_ERR_SUCCESS;
}

void pah8series_ppg_polling_STRESS_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_polling;
        flags.alg_mode = pah_alg_mode_HRV;
        if (!pah_init_with_flags(&flags)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "pah_init_with_flags() fail. \n");
            Error_Handler();
        }
    }
}

void pah8series_ppg_STRESS_start(void)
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
void pah8series_ppg_STRESS_stop(void)
{
    /* log */
    log_pah8series_no_touch();
    _state.alg_status = alg_status_close;
    _state.Tuning = 0;
    stop_healthcare();
    _state.status = main_status_idle;
}

/*V2.5 */
void pah8series_ppg_dri_STRESS_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp, pah_ppg_data_t *ppg_data)
{
    (void)has_interrupt_button;
    pah_ret ret = pah_err_unknown;

    if (_state.status == main_status_start_healthcare) {
        if (*has_interrupt_pah) {
            /*V2.51 */
            *has_interrupt_pah = false;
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
void pah8series_ppg_polling_STRESS_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button)
{
    (void)has_interrupt_button;
    pah_ret ret = pah_err_unknown;

    /* unused */
    if (*has_interrupt_pah) {
        *has_interrupt_pah = false;
    }

    if (_state.status == main_status_start_healthcare) {
        /*V2.51 */
        *has_interrupt_pah = false;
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

                    report_fifo_data_stress(timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);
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
    else if (_state.status == main_status_idle) {}
}

/*V2.5 */
void stress_alg_task(int grade, pah_ppg_data_t *ppg_data)
{

    stress_grade = grade;
    switch (_state.alg_status) {
        case alg_status_process:
        {
            report_ppg_data_to_algo(ppg_data, &_state, 50.0f);
            stress_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
            _state.alg_status = alg_status_idle;
        }
        break;

        case alg_status_close:
        {
            stress_algorithm_close();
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
static void report_fifo_data_stress(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched)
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

static bool stress_algorithm_calculate(pah8series_data_t *pxialg_data, uint32_t ch_num)
{
    (void)ch_num;
    bool has_updated = false;

#if defined(ENABLE_PXI_ALG_STRESS)

    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {
        int buffer_size = 0;

        /*memset(&_sdnn_state, 0, sizeof(_sdnn_state)); */
        memset(&_stress_state, 0, sizeof(_stress_state));
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "HRVGetVersion() = %d \n", HRVGetVersion());

        buffer_size = HRVGetMemorySize(STRESS_ENABLE_LHR, STRESS_COLLECTION_SECONDS, STRESS_SAMPLING_RATE);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "HRVGetMemorySize(), open_size = %d \n", buffer_size);

        if (!buffer_size) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "HRVGetMemorySize(), failed to get memory size \n");
            return 0;
        }

/*        _stress_state.pBuffer = (uint8_t*)SENSOR_MALLOC(buffer_size); */
/*        if (!_stress_state.pBuffer) */
/*        { */
/*          SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Out of memory \n"); */
/*          return 0; */
/*        } */
#ifdef _ALGO_NON_USE_HEAP_SIZE
        /*ASSERT(sizeof(pah_alg_buffer)>=pxialg_open_size); */
        if (sizeof(pah_alg_buffer) >= buffer_size) {
            memset(pah_alg_buffer, 0x00, sizeof(pah_alg_buffer));
            _stress_state.pBuffer = pah_alg_buffer;
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "STRESS_buffer_size_not enough \n");
            return false;
        }

#else
        _stress_state.pBuffer = (uint8_t *)SENSOR_MALLOC(buffer_size);

        if (!_stress_state.pBuffer) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "STRESS_buffer_size_not enough \n");
            return false;
        }

#endif

        if (!HRVOpen(_stress_state.pBuffer)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "STRESSOpen() failed. \n");
            return 0;
        }
        duration_total = 0;

        _state.pxialg_has_init = true;
    }

    /* Calculate STRESS */
    run_stress_pxialg(pxialg_data->time, (const uint32_t *)pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel, pxialg_data->nf_ppg_channel, pxialg_data->touch_flag);

#endif // ENABLE_PXI_ALG_STRESS

    return has_updated;
}

static uint8_t run_stress_pxialg(uint32_t duration, const uint32_t *ppg_data, uint32_t ppg_count_per_ch, uint32_t ppg_ch_num, uint8_t touch_flag)
{
    uint32_t i = 0;
    uint32_t green1_index = 0, green2_index = 0;
    float duration_new = 0;

    if (_stress_state.has_got_stress) {
        return 1;
    }

    if (ppg_ch_num == 2) {
        green1_index = 0;
        green2_index = 1;
    }
    else if (ppg_ch_num == 1) {
        green1_index = 0;
        green2_index = 0;
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "Not support ppg_ch_num = %d \n", ppg_ch_num);
        return 0;
    }

    /*HRVSetDiffTime((float)duration, ppg_count_per_ch); */
    duration_new = (float)duration;
    float timeInterval = duration_new / ppg_count_per_ch;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "timeInterval = "LOG_FLOAT_MARKER "  \n", LOG_FLOAT(timeInterval));
    for (i = 0; i < ppg_count_per_ch; ++i) {
        uint32_t green1 = ppg_data[i * ppg_ch_num + green1_index];
        uint32_t green2 = ppg_data[i * ppg_ch_num + green2_index];

        float raw_data = (float)green1 + (float)green2;
        HRVSetDiffTime(timeInterval, 1);
        HRVProcess(touch_flag, raw_data);

        duration_total += timeInterval;
        /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Ready = %d\r\n", HRVGetReadyFlag()); */

        if ((duration_total > 25000) && (!HRVGetReadyFlag())) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "PPG Raw data is too Weak\r\n");
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "TEST Stop\r\n");
            stress_algorithm_close();
            stop_healthcare();
            _state.status = main_status_idle;
            return 1;
        }

        /*if(HRVGetReadyFlag()) */
        if (STRESS_ReadyFlag == 1 || HRVGetReadyFlag()) {
            STRESS_ReadyFlag = 1;
            _stress_state.collect_duration += timeInterval;
            /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "collect_duration = %d \n", (int)_stress_state.collect_duration); */

            if (_stress_state.collect_duration > (STRESS_COLLECTION_SECONDS * 1000)) {
                float Stress = 0;
                int HRAvg = 0;
                int Anomaly_Flag = 0;
                HRAvg = HRVGetHRAvg();

                /*SDNN = HRVGetSDNN(); */
                Stress = HRVGetStress(stress_grade);
                float SQ_Stress = HRVGetRRIQuality();
                Anomaly_Flag = HRVGetAnomalyFlag();
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "HRAvg = %d  Stress = "LOG_FLOAT_MARKER "  STRESS_Quality = "LOG_FLOAT_MARKER "  Anomaly_Flag= %d \n", HRAvg, LOG_FLOAT(Stress), LOG_FLOAT(SQ_Stress), Anomaly_Flag);

                if (SQ_Stress > 0.4f) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "STRESS_Quality Good\n");
                }
                else {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "STRESS_Quality Weak\n");
                }

                if (Stress >= 80 && Stress <= 100) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Stress_Level High\n");
                }
                else if (Stress >= 60 && Stress < 80) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Stress_Level Medium\n");
                }
                else if (Stress >= 30 && Stress < 60) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Stress_Level Normal\n");
                }
                else {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Stress_Level Relaxed\n");
                }

                set_hrv_stress_result((int)Stress);

                log_pah8series_no_touch();
                stress_algorithm_close();
                stop_healthcare();
                _state.status = main_status_idle;
                _stress_state.has_got_stress = 1;
                return 1;
            }
        }
    }

    /*duration_total+=duration; */
    /*SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "total_duration = "LOG_FLOAT_MARKER" \n", duration_total); */
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "total_duration = "LOG_FLOAT_MARKER " \n", LOG_FLOAT(duration_total));

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Ready = %d\r\n", STRESS_ReadyFlag);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "collect_duration = %d \n", (int)_stress_state.collect_duration);

    return 1;
}

static void stress_algorithm_close(void)
{
#if defined(ENABLE_PXI_ALG_STRESS)
    HRVClose();
    if (_stress_state.pBuffer) {

#ifndef _ALGO_NON_USE_HEAP_SIZE
        SENSOR_FREE(_stress_state.pBuffer);
#endif
        /*SENSOR_FREE(_stress_state.pBuffer); */
        _stress_state.pBuffer = NULL;
    }
    _state.pxialg_has_init = 0;
    need_log_header = true;
    stress_grade = 0;
    STRESS_ReadyFlag = 0;
#endif // ENABLE_PXI_ALG_STRESS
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
static bool stress_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num)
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
    /* stress */
    if (_state.pxialg_data.touch_flag) {
        stress_algorithm_calculate(&_state.pxialg_data, ch_num);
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
