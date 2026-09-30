/* c */
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/*#include "main.h" */
#include "pah_815x_comm.h"
#include "pah_815x_config.h"
#include "pah_815x_main.h"
#include "pah_hrv_alg.h"
/* HRV algorithm */
#include "pxialg_hrv.h"

typedef struct {
    /* pxialg */
    void *pxialg_buffer;
    pah_815x_data_t pxialg_data;
    bool pxialg_has_init;
    uint64_t last_report_time;
} main_hrv_state_s;

#define HRV_ENABLE_LHR            1

#define HRV_SAMPLING_RATE        25

#define HRV_COLLECTION_SECONDS  180    /* HRV measure seconds */

static main_hrv_state_s _state;
static hrv_state_s _hrv_state;
static bool need_log_header = true;

static uint32_t duration_total = 0;

static float SDNN = 0.0f;
static uint8_t HRAvg = 0;
static float SQ_SDNN = 0.0f;
static uint8_t AnomalyFlag = 0;
uint8_t SDNN_ReadyFlag = 0;

/*============================================================================
   STATIC FUNCTION PROTOTYPES
   ============================================================================*/

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode);
static void log_pah8series_data(const pah_815x_data_t *data);
static bool hrv_algorithm_calculate(pah_815x_data_t *pxialg_data, uint32_t ch_num);
static bool hrv_algorithm_process(pah_815x_data_t *pxialg_data, uint32_t ch_num);
static uint8_t run_hrv_pxialg(uint32_t duration, const uint32_t *ppg_data, uint32_t ppg_count_per_ch, uint32_t ppg_ch_num, uint8_t touch_flag);

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode)
{
    /*log pah8series data header */
    /* (1)Using total channel numbers; */
    /* (2)reserved; */
    /* (3)reserved; */
    /* (4)IR channel number; */
    /* (5)MEMS mode 0:2G, 1:4G, 2:8G */
    /*LOG_PRINT("PPG CH#, %d, %d, %d, %d, %d\n", ch_num, SETTING_VERSION, 0, ir_ch_num, g_sensor_mode); */
    /*LOG_PRINT("PPG CH#, %d, %d, %d, %d, %d\n", ch_num, get_ppg_setting_version(), 0, ir_ch_num, g_sensor_mode); */
    /*LOG_PRINT("PPG CH#, %d, %d, %d, %d\n", ch_num, 0, ir_ch_num, g_sensor_mode); */
    LOG_PRINT("PPG CH#, %d, %d, %d, %d, %d\n", ch_num, 0, 0, ir_ch_num, g_sensor_mode);
}

static void log_pah8series_data(const pah_815x_data_t *pxialg_data)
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
#else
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
#endif
    LOG_PRINT("\n");
}

bool  report_fifo_data_hrv(uint32_t ppg_timestamp,
                           uint32_t time_period,
                           uint32_t *ppg_data,
                           uint8_t ppg_size,
                           uint8_t ch_num,
                           int16_t *acc_data,
                           uint8_t acc_size,
                           float *SDNN_out,
                           uint8_t *HR_out,
                           float *SDNN_singal_quality_out,
                           uint8_t *AnomalyFlag_out,
                           uint8_t *got_sdnn,
                           uint8_t *got_time_out,
                           uint8_t is_touched)
{
/*    ALG_PRINT("time_period = %d  timestamp =%d \n", time_period , ppg_timestamp); */
    (void)ppg_timestamp;
    _state.pxialg_data.mems_data = acc_data;
    _state.pxialg_data.nf_mems = acc_size;
    _state.pxialg_data.touch_flag = is_touched < 2 ? 1 : 0;
    _state.pxialg_data.time = time_period;
    _state.pxialg_data.ppg_data = (int32_t *)ppg_data;

    _state.pxialg_data.nf_ppg_channel = ch_num;
    _state.pxialg_data.nf_ppg_per_channel = ppg_size;
    ++_state.pxialg_data.frame_count;
/*    ALG_PRINT("_state.pxialg_data.time = %d  timestamp =%d \n", _state.pxialg_data.time , ppg_timestamp); */
    hrv_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
    *SDNN_out = SDNN;
    *HR_out = HRAvg;
    *SDNN_singal_quality_out = SQ_SDNN;
    *got_sdnn = _hrv_state.has_got_sdnn;
    *got_time_out = _hrv_state.has_time_out;
    *AnomalyFlag_out = AnomalyFlag;
    return true;
}

bool hrv_data_into_hrv_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, float *HRV_out, uint8_t *HRV_withHR, float *HRV_singal_quality, uint8_t *HRV_Anomaly, uint8_t *got_hrv, uint8_t *got_time_out, uint8_t *ppg_work_status)
{
    bool ret = false;

    if (get_ppg_data_ready()) {
        ret = report_fifo_data_hrv((uint32_t)data->end_timestamp, data->duration, (uint32_t *)data->ppg_raw_data, data->sample_num_per_ch, data->ch_num, acc_data, acc_num /*acc_num*/, HRV_out, HRV_withHR, HRV_singal_quality, HRV_Anomaly, got_hrv, got_time_out, data->is_touched);
        clear_ppg_data_ready();
    }

    if ((get_ppg_enable()) != (*ppg_work_status)) {
        hrv_algorithm_close();
        *ppg_work_status = get_ppg_enable();
    }

    if (*got_hrv == 1 || *got_time_out == 1) {
        pah_sensor_stop();
        hrv_algorithm_close();
    }

    return ret;
}

static bool hrv_algorithm_process(pah_815x_data_t *pxialg_data, uint32_t ch_num)
{
    (void)pxialg_data;
    /* log header */
    if (need_log_header) {
        need_log_header = false;
        log_pah8series_data_header(ch_num, PPG_IR_CH_NUM, ALG_GSENSOR_MODE);
    }

    /* log */
    log_pah8series_data(&_state.pxialg_data);
    /* hrv */
    if (_state.pxialg_data.touch_flag) {
        hrv_algorithm_calculate(&_state.pxialg_data, ch_num);
    }
    return true;
}

static bool hrv_algorithm_calculate(pah_815x_data_t *pxialg_data, uint32_t ch_num)
{
    (void)ch_num;
    bool has_updated = false;

#if defined(ENABLE_PXI_ALG_HRV)
    /*uint8_t ret = 0; */
    /* Algorithm support only data length >= 10 */
    if (pxialg_data->nf_ppg_per_channel < 10) {
        LOG_PRINT("hrv_algorithm_calculate(). fifo_data_num_per_ch = %d, is not enough to run algorithm \n", pxialg_data->nf_ppg_per_channel);
        return false;
    }
    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {
        int buffer_size = 0;

        /*memset(&_sdnn_state, 0, sizeof(_sdnn_state)); */
        memset(&_hrv_state, 0, sizeof(_hrv_state));
        LOG_PRINT("HRVGetVersion() = %d \n", HRVGetVersion());

        buffer_size = HRVGetMemorySize(HRV_ENABLE_LHR, HRV_COLLECTION_SECONDS, HRV_SAMPLING_RATE);
        LOG_PRINT("HRVGetMemorySize(), open_size = %d \n", buffer_size);

        if (!buffer_size) {
            LOG_PRINT("HRVGetMemorySize(), failed to get memory size \n");
            return 0;
        }

        _hrv_state.pBuffer = (uint8_t *)malloc(buffer_size);
        if (!_hrv_state.pBuffer) {
            LOG_PRINT("Out of memory \n");
            return 0;
        }

        if (!HRVOpen(_hrv_state.pBuffer)) {
            LOG_PRINT("HRVOpen() failed. \n");
            return 0;
        }
        duration_total = 0;

        _state.pxialg_has_init = true;
    }

    /* Calculate HRV */
    run_hrv_pxialg(pxialg_data->time, (const uint32_t *)pxialg_data->ppg_data, pxialg_data->nf_ppg_per_channel, pxialg_data->nf_ppg_channel, pxialg_data->touch_flag);

#endif // ENABLE_PXI_ALG_HRV

    return has_updated;
}

static uint8_t run_hrv_pxialg(uint32_t duration, const uint32_t *ppg_data, uint32_t ppg_count_per_ch, uint32_t ppg_ch_num, uint8_t touch_flag)
{
    uint32_t i = 0;
    uint32_t green1_index = 0;
    float duration_new = 0;

    if (_hrv_state.has_got_sdnn) {
        return 1;
    }

    if (ppg_ch_num == 1) {
        green1_index = 0;
    }
    else {
        LOG_PRINT("Not support ppg_ch_num = %d \n", ppg_ch_num);
        return 0;
    }

    duration_new = (float)duration;
    float timeInterval = duration_new / ppg_count_per_ch;
    LOG_PRINT("timeInterval = %f  \n", timeInterval);

    for (i = 0; i < ppg_count_per_ch; ++i) {
        uint32_t green1 = ppg_data[i * ppg_ch_num + green1_index];

        HRVSetDiffTime(timeInterval, 1);
        HRVProcess(touch_flag, green1);

        duration_total += timeInterval;

        if ((duration_total > 25000) && (!HRVGetReadyFlag())) {
            LOG_PRINT("PPG Raw data is too Weak\r\n");
            LOG_PRINT("TEST Stop\r\n");
            hrv_algorithm_close();
            _hrv_state.has_time_out = 1;
            return 1;
        }

        if (SDNN_ReadyFlag == 1 || HRVGetReadyFlag()) {
            SDNN_ReadyFlag = 1;
            _hrv_state.collect_duration += timeInterval;
            /*LOG_PRINT("collect_duration = %d \n", (int)_hrv_state.collect_duration); */

            if (_hrv_state.collect_duration > (HRV_COLLECTION_SECONDS * 1000)) {
                float SDNN = 0;
                int HRAvg = 0;
                int Anomaly_Flag = 0;
                HRAvg = HRVGetHRAvg();
                SDNN = HRVGetSDNN();
                float HRV_Quality = HRVGetRRIQuality();
                Anomaly_Flag = HRVGetAnomalyFlag();
                LOG_PRINT("HRAvg = %d  SDNN = %f  HRV_Quality = %f  Anomaly_Flag= %d \n", HRAvg, SDNN, HRV_Quality, Anomaly_Flag);

                if (HRV_Quality > 0.4f) {
                    LOG_PRINT("HRV_Quality Good\n");
                }
                else {
                    LOG_PRINT("HRV_Quality Weak\n");
                }

                hrv_algorithm_close();
                _hrv_state.has_got_sdnn = 1;

                return 1;
            }
        }
    }

    LOG_PRINT("total_duration = %d \n", duration_total);

    LOG_PRINT("Ready = %d\r\n", SDNN_ReadyFlag);
    LOG_PRINT("collect_duration = %d \n", (int)_hrv_state.collect_duration);

    return 1;
}

void hrv_algorithm_close(void)
{

#if defined(ENABLE_PXI_ALG_HRV)
    HRVClose();
    if (_hrv_state.pBuffer) {
        free(_hrv_state.pBuffer);
        _hrv_state.pBuffer = NULL;
    }
    _state.pxialg_has_init = 0;
#endif // ENABLE_PXI_ALG_HRV
}
