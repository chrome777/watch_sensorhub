/* gsensor */
/*#include "accelerometer.h" */

/* platform support */
//#include "system_clock.h"

/*#include "debug_log.h" */

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "../PAH8112/pah_comm.h"
#include "../PAH8112/pah_driver_types.h"
#include "../PAH8112/pah_driver.h"
#include "../PAH8112/pah_8112_internal.h"
#include "pah8series_config.h"

/* RRI algorithm */
#include "../PxiAlg/RRI/v3022/pxialg_hrv_v3.h"

/* c */
#include <string.h>
#include <stdlib.h>

#ifdef USE_HR_SENSOR_PAH8112
/*============================================================================
   STATIC VARIABLES
   ============================================================================*/
static bool need_log_header = true;
static main_state_s _state;
static pah_flags_s flags;

static uint32_t Expo_time_backup[3] = { 0 };
static uint8_t LEDDAC_backup[3] = { 0 };

__attribute__ ((unused))static uint8_t Timing_Tuning_init = 0;

/*============================================================================
   STATIC VARIABLES---RRI
   ============================================================================*/

#define RRI_ENABLE_LHR            1

#define RRI_SAMPLING_RATE        100

typedef struct {
    void *pBuffer;
    float collect_duration;
    uint8_t has_got_sdnn;
} rri_state_s;

static rri_state_s _rri_state;

static uint32_t duration_total = 0;

/*============================================================================
   STATIC FUNCTION PROTOTYPES
   ============================================================================*/

__attribute__ ((unused))static void start_healthcare_ppg(void);
static void start_healthcare_ppg_touch(void);
static void start_healthcare_touch_only(void);
static void stop_healthcare(void);
static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode);
static void log_pah8series_data(const pah8series_data_t *data);
static void log_pah8series_no_touch(void);
/*static void pah8112_ae_info_check(void); */
static void pah8112_ae_info_check(pah8series_data_t *pxialg_data, bool Tuning);

static void report_fifo_data_rri(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched);
static bool rri_algorithm_calculate(pah8series_data_t *pxialg_data, uint32_t ch_num);
static bool run_rri_pxialg(uint32_t duration, const uint32_t *ppg_data, uint32_t ppg_count_per_ch, uint32_t ppg_ch_num, uint8_t touch_flag);

static bool rri_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num);

static void rri_algorithm_close(void);

static void Error_Handler(void);

int pah8series_ppg_dri_RRI_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_dri;
        flags.alg_mode = pah_alg_mode_RRI;
        if (!pah_init_with_flags(&flags)) {
            debug_printf("pah_init_with_flags() fail. \n");
            Error_Handler();

            return IOT_ERR_S_FAILURE;
        }

        return IOT_ERR_SUCCESS;
    }
}

void pah8series_ppg_polling_RRI_init(void)
{
    memset(&_state, 0, sizeof(_state));
    /* PAH */
    {
        pah_flags_default(&flags);
        flags.stream = pah_stream_polling;
        flags.alg_mode = pah_alg_mode_RRI;
        if (!pah_init_with_flags(&flags)) {
            debug_printf("pah_init_with_flags() fail. \n");
            Error_Handler();
        }
    }
}

void pah8series_ppg_RRI_start(void)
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

void pah8series_ppg_RRI_stop(void)
{
/* log */
    log_pah8series_no_touch();
    rri_algorithm_close();

    stop_healthcare();
    _state.status = main_status_idle;
}

void pah8series_ppg_dri_RRI_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button, volatile uint64_t *interrupt_pah_timestamp, pah_ppg_data_t *ppg_data)
{
    pah_ret ret = pah_err_unknown;

    if (_state.status == main_status_start_healthcare) {
        if (*has_interrupt_pah) {
            *has_interrupt_pah = false;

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

                        pah_get_original_data(ppg_data, *interrupt_pah_timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);

                        _state.alg_status = alg_status_process;
                    }
                    else {
                        /* log */
                        log_pah8series_no_touch();
                        rri_algorithm_close();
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
                debug_printf("pah_task fail, ret = %d \n", ret);
                Error_Handler();
            }
        }

        if (*has_interrupt_button) {
            *has_interrupt_button = false;

            pah8series_ppg_RRI_stop();
        }
    }
    else if (_state.status == main_status_idle) {
        if (*has_interrupt_button) {
            *has_interrupt_button = false;

            pah8series_ppg_RRI_start();
        }
    }
}

void pah8series_ppg_polling_RRI_task(volatile bool *has_interrupt_pah, volatile bool *has_interrupt_button)
{
    pah_ret ret = pah_err_unknown;

    /* unused */
    if (*has_interrupt_pah) {
        *has_interrupt_pah = false;
    }

    if (_state.status == main_status_start_healthcare) {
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

                    report_fifo_data_rri(timestamp, fifo_data, fifo_data_num_per_ch, fifo_ch_num, is_touched);
                }
                else {
                    /* log */
                    log_pah8series_no_touch();
                    rri_algorithm_close();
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
            debug_printf("pah_task fail, ret = %d \n", ret);
            Error_Handler();
        }

        if (*has_interrupt_button) {
            *has_interrupt_button = false;

            pah8series_ppg_RRI_stop();
        }
    }
    else if (_state.status == main_status_idle) {
        if (*has_interrupt_button) {
            *has_interrupt_button = false;

            pah8series_ppg_RRI_start();
        }
    }
}

bool rri_alg_task(pah_ppg_data_t *ppg_data)
{
    bool ret = false;

    switch (_state.alg_status) {
        case alg_status_process:
            report_ppg_data_to_algo(ppg_data, &_state, 10.0f);
            ret = rri_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
            _state.alg_status = alg_status_idle;
            break;
        case alg_status_close:
            rri_algorithm_close();
            _state.alg_status = alg_status_idle;
            break;
        case alg_status_idle:
            break;
        default:
            break;
    }

    return ret;
}

static void report_fifo_data_rri(uint64_t timestamp, uint8_t *fifo_data, uint32_t fifo_data_num_per_ch, uint32_t ch_num, bool is_touched)
{
    /* gsensor */

    _state.pxialg_data.mems_data = _state.mems_data;
    _state.pxialg_data.nf_mems = fifo_data_num_per_ch;

    _state.pxialg_data.touch_flag = is_touched ? 1 : 0;
    _state.pxialg_data.time = (uint32_t)(timestamp - _state.last_report_time);
    _state.pxialg_data.ppg_data = (int32_t *)fifo_data;
    _state.pxialg_data.nf_ppg_channel = ch_num;
    _state.pxialg_data.nf_ppg_per_channel = fifo_data_num_per_ch;
    ++_state.pxialg_data.frame_count;

    _state.last_report_time = timestamp;
#ifdef Timing_Tuning
    if (Timing_Tuning_init) {
        pah_do_timing_tuning(_state.pxialg_data.time, _state.pxialg_data.nf_ppg_per_channel, 10.0f);
    }
    Timing_Tuning_init = 1;
#endif

/*    pah8112_ae_info_read(_state.Expo_time, _state.LEDDAC, &_state.Touch_data); */
    _state.alg_status = alg_status_process;
}

static bool rri_algorithm_calculate(pah8series_data_t *pxialg_data, uint32_t ch_num)
{
    (void)ch_num;
    bool has_updated = false;

#if defined(ENABLE_PXI_ALG_RRI)
    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {
        int buffer_size = 0;

        /*memset(&_sdnn_state, 0, sizeof(_sdnn_state)); */
        memset(&_rri_state, 0, sizeof(_rri_state));
        log_printf("HHRVGetVersion() = %d \n", HHRVGetVersion());

        buffer_size = HHRVGetMemorySize(RRI_ENABLE_LHR, RRI_COLLECTION_SECONDS, RRI_SAMPLING_RATE);

        log_printf("HHRVGetMemorySize(), open_size = %d \n", buffer_size);
        if (!buffer_size) {
            debug_printf("HHRVGetMemorySize(), failed to get memory size \n");
            return 0;
        }
        _rri_state.pBuffer = (uint8_t *)malloc(buffer_size);

        if (!_rri_state.pBuffer) {
            debug_printf("Out of memory \n");
            return 0;
        }

        if (!HHRVOpen(_rri_state.pBuffer)) {
            debug_printf("RRIOpen() failed. \n");
            return 0;
        }

        duration_total = 0;
        _state.pxialg_has_init = true;
    }

    /* Calculate RRI */
    has_updated = run_rri_pxialg(pxialg_data->time, (const uint32_t *)pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel, pxialg_data->nf_ppg_channel, pxialg_data->touch_flag);

#endif // ENABLE_PXI_ALG_RRI

    return has_updated;
}

#if defined(ENABLE_PXI_ALG_RRI)
static bool run_rri_pxialg(uint32_t duration, const uint32_t *ppg_data, uint32_t ppg_count_per_ch, uint32_t ppg_ch_num, uint8_t touch_flag)
{
    bool ret = false;
    uint32_t i = 0;
    uint32_t green1_index = 0;
    float rri;
    float rri_time_point;
    int rri_confidence = 0;

    for (i = 0; i < ppg_count_per_ch; ++i) {
        uint32_t green1 = ppg_data[i * ppg_ch_num + green1_index];
        float raw_data = (float)green1;

        HHRVProcess(touch_flag, raw_data, (float)duration / ppg_count_per_ch);

        if (HHRVGetOnlineRRIReportFlag() == 1) {
            rri = HHRVGetOnlineRRI();
            rri_time_point = HHRVGetOnlineRRITimePoint();
            rri_confidence = HHRVGetOnlineRRIConfidenceLevel();
            /*NRF_LOG_FLUSH(); */
            log_printf("rri = %d  rri_confidence_level= %d  rri_time_point = %d \n", (int)rri, rri_confidence, (int)rri_time_point);

            set_rri_result((int)rri);

            ret = true;
        }
    }

    duration_total += duration;

    return ret;
}

#endif // ENABLE_PXI_ALG_RRI

static void rri_algorithm_close(void)
{
#if defined(ENABLE_PXI_ALG_RRI)
    if (_state.pxialg_has_init) {
        HHRVClose();
        if (_rri_state.pBuffer) {
            free(_rri_state.pBuffer);
            _rri_state.pBuffer = NULL;
        }
        _state.pxialg_has_init = false;
    }
#endif // ENABLE_PXI_ALG_RRI
}

static bool rri_algorithm_process(pah8series_data_t *pxialg_data, uint32_t ch_num)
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

    /* rri */
    if (_state.pxialg_data.touch_flag) {
        return rri_algorithm_calculate(&_state.pxialg_data, ch_num);
    }

    return true;
}

__attribute__ ((unused))static void start_healthcare_ppg(void)
{
    /* gsensor */

    /* PAH */
    if (!pah_enter_mode(pah_ppg_mode)) {
        Error_Handler();
    }

    _state.last_report_time = sensor_get_ms();
    Timing_Tuning_init = 0;
}

static void start_healthcare_ppg_touch(void)
{
    /* gsensor */

    /* PAH */
    if (!pah_enter_mode(pah_ppg_touch_mode)) {
        Error_Handler();
    }

    _state.last_report_time = sensor_get_ms();
    Timing_Tuning_init = 0;
}

static void start_healthcare_touch_only(void)
{
    /* gsensor */

    /* PAH */
    if (!pah_enter_mode(pah_touch_mode)) {
        Error_Handler();
    }
}

static void stop_healthcare(void)
{
    /* gsensor */

    /* PAH */
    if (!pah_enter_mode(pah_stop_mode)) {
        Error_Handler();
    }
}

static void pah8112_ae_info_check(pah8series_data_t *pxialg_data, bool Tuning)
{
    uint8_t i;
    uint32_t MIN = 0;
    float VAR_MAX = 0;
    float AE_VAR = 0;
    uint8_t wear_enable_log = 0;
    uint32_t *Expo_time = _state.Expo_time;
    uint8_t *LEDDAC = _state.LEDDAC;
    uint16_t Touch_data = _state.Touch_data;

    int wear_index = 0;

#if defined(ENABLE_PXI_ALG_HRD)
    pah8series_get_wear_index(Expo_time, LEDDAC, 0, &wear_index);
#ifdef WEAR_INDEX_EN
    wear_enable_log = 1;
    if ((wear_index) & (pxialg_data->touch_flag)) {
        pxialg_data->touch_flag = 0x11;
    }
#endif
#endif // ENABLE_PXI_ALG_HRD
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
    log_printf("INFO, %d, %d, %d, %d, %d, %d, ", Expo_time[0], Expo_time[1], Expo_time[2], LEDDAC[0], LEDDAC[1], LEDDAC[2]);
    log_printf("VAR " LOG_FLOAT_MARKER ", Wear %d level %d, Tuning %d, T_Data %d, \n", LOG_FLOAT(VAR_MAX), wear_enable_log, wear_index, Tuning, Touch_data);
}

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode)
{
    /*log pah8series data header */
    /* (1)Using total channel numbers; */
    /* (2)reserved; */
    /* (3)reserved; */
    /* (4)IR channel number; */
    /* (5)MEMS mode 0:2G, 1:4G, 2:8G */
    log_printf("PPG CH#, %d, %d, %d, %d, %d\n", ch_num, 100, 0, ir_ch_num, g_sensor_mode);
}

static void log_pah8series_data(const pah8series_data_t *pxialg_data)
{
    int i = 0;
    uint32_t *ppg_data = (uint32_t *)pxialg_data->ppg_data;
    int16_t *mems_data = pxialg_data->mems_data;
    int data_num = pxialg_data->nf_ppg_channel * pxialg_data->nf_ppg_per_channel;

    log_printf("Frame Count, %d \n", pxialg_data->frame_count);
    log_printf("Time, %d \n", pxialg_data->time);
    log_printf("PPG, %d, %d, ", pxialg_data->touch_flag, data_num);
    for (i = 0; i < data_num; ++i) {
        log_printf("%d, ", *ppg_data);
        ppg_data++;
    }
    log_printf("\n");
    log_printf("MEMS, %d, ", pxialg_data->nf_mems);
    /* NRF_LOG_FLUSH(); */
    for (i = 0; i < (int)pxialg_data->nf_mems * 3; ++i) {
        log_printf("%d, ", *mems_data);
        mems_data++;
    }
    log_printf("\n");
    /* NRF_LOG_FLUSH(); */
}

static void log_pah8series_no_touch(void)
{
    static const int DUMMY_PPG_DATA_NUM = 20;
    static const int DUMMY_PPG_CH_NUM = 2;
    int i = 0;

    log_printf("Frame Count, 0 \n");
    log_printf("Time, %d \n", DUMMY_PPG_DATA_NUM * 50); /* 20Hz = 50ms */
    log_printf("PPG, 0, %d, ", DUMMY_PPG_DATA_NUM * DUMMY_PPG_CH_NUM);
    for (i = 0; i < DUMMY_PPG_DATA_NUM * DUMMY_PPG_CH_NUM; i++) {
        log_printf("0, ");
    }
    log_printf("\n");
    log_printf("MEMS, %d, ", DUMMY_PPG_DATA_NUM);
    for (i = 0; i < DUMMY_PPG_DATA_NUM * 3; ++i) {
        log_printf("0, ");
    }
    log_printf("\n\n");
    need_log_header = true;
}

static void Error_Handler(void)
{
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "GOT ERROR !!! \n");
    //while (1) {}
}

#endif
