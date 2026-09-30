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
#include "pah_RR_alg_V30x.h"
/* HRV algorithm */
#include "pxialg_rr_v30x.h"

typedef struct {
    /* pxialg */
    void *pxialg_buffer;
    pah_815x_data_t pxialg_data;
    bool pxialg_has_init;
    uint64_t last_report_time;
} main_rr2_state_s;

static bool need_log_header = true;
static main_rr2_state_s _state;

float rri = 0.0f;
float rri_time_point = 0.0f;
int rri_confidence = 0;
int rr = 0;

static uint32_t duration_total = 0;

/*============================================================================
   STATIC FUNCTION PROTOTYPES
   ============================================================================*/

static void log_pah8series_data_header(uint32_t ch_num, uint32_t ir_ch_num, uint32_t g_sensor_mode);
static void log_pah8series_data(const pah_815x_data_t *data);
static bool rr_2_algorithm_calculate(pah_815x_data_t *pxialg_data, uint32_t ch_num);
static bool rr_2_algorithm_process(pah_815x_data_t *pxialg_data, uint32_t ch_num);
static bool run_rr_2_pxialg(const pah_815x_data_t *pxialg_data);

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

bool  report_fifo_data_rr_2(uint32_t ppg_timestamp,
                            uint32_t time_period,
                            uint32_t *ppg_data,
                            uint8_t ppg_size,
                            uint8_t ch_num,
                            int16_t *acc_data,
                            uint8_t acc_size,
                            int *RR_out,
                            float *RRI,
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
    rr_2_algorithm_process(&_state.pxialg_data, _state.pxialg_data.nf_ppg_channel);
    *RR_out = rr;
    *RRI = rri;

    return true;
}

bool rr_data_into_rr_algo(ppg_data_out *data, int16_t *acc_data, uint8_t acc_num, int *RR_out_2, float *RRI_out_2, uint8_t *ppg_work_status)
{
    bool ret = false;

    if (get_ppg_data_ready()) {
        ret = report_fifo_data_rr_2((uint32_t)data->end_timestamp, data->duration, (uint32_t *)data->ppg_raw_data, data->sample_num_per_ch, data->ch_num, acc_data, acc_num /*acc_num*/, RR_out_2, RRI_out_2, data->is_touched);
        clear_ppg_data_ready();
    }

    if (get_ppg_enable() != *ppg_work_status) {
        rr_2_algorithm_close();
        *ppg_work_status = get_ppg_enable();
    }

    return ret;
}

static bool rr_2_algorithm_process(pah_815x_data_t *pxialg_data, uint32_t ch_num)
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
        rr_2_algorithm_calculate(&_state.pxialg_data, ch_num);
    }
    return true;
}

static bool rr_2_algorithm_calculate(pah_815x_data_t *pxialg_data, uint32_t ch_num)
{
    (void)ch_num;
    bool has_updated = false;

#if defined(ENABLE_PXI_ALG_RR_2)
    /*uint8_t ret = 0; */
    /* Algorithm support only data length >= 10 */

    /* Initialize algorithm */
    if (!_state.pxialg_has_init) {
        memset(&_state, 0, sizeof(_state));
        LOG_PRINT("RR_GetVersion() = %d \n", RESPGetVersion());

        int buffer_size = RESPGetMemorySize(0, 1, 60, 25);
        LOG_PRINT("RR_buffer_size = %d  \n", buffer_size);

        _state.pxialg_buffer = (void *)malloc(buffer_size);

        if (!buffer_size) {
            LOG_PRINT("RRVGetMemorySize(), failed to get memory size \n");
            return 0;
        }
        if (!RESPOpen(_state.pxialg_buffer)) {
            LOG_PRINT("Out of memory \n \n");
            return 0;
        }

        _state.pxialg_has_init = true;
    }
    /* Calculate HRV */
    run_rr_2_pxialg(pxialg_data);
#endif

    return has_updated;
}

static bool run_rr_2_pxialg(const pah_815x_data_t *pxialg_data)
{
    uint32_t *ppg_data = (uint32_t *)pxialg_data->ppg_data;
    /*int16_t *mems_data      = pxialg_data->mems_data; */
    int ppg_ch_num = pxialg_data->nf_ppg_channel;
    int nf_ppg_per_channel = pxialg_data->nf_ppg_per_channel;
    /*int nf_mems             = pxialg_data->nf_mems ; */
    uint32_t duration = pxialg_data->time;
    uint8_t touch_flag = pxialg_data->touch_flag;
    uint32_t Green = 0;
    uint32_t green1_index = 0;

    for (int i = 0; i < nf_ppg_per_channel; ++i) {
        Green = ppg_data[i * ppg_ch_num + green1_index];
        float raw_data = (float)Green;
        RESPProcess(touch_flag, raw_data, (float)duration / nf_ppg_per_channel);
        if (HHRVGetOnlineRRIReportFlag() == 1) {
            rri = HHRVGetOnlineRRI();
            rri_time_point = HHRVGetOnlineRRITimePoint();
            rr = RESPGetRR();
            LOG_PRINT("rri = %d,  rri_confidence_level= %d,  rri_time_point = %d, rr= %d,  \n", (int)rri, rri_confidence, (int)rri_time_point, rr);
        }
    }
    duration_total += duration;
    return true;
}

void rr_2_algorithm_close(void)
{

#if defined(ENABLE_PXI_ALG_RR_2)
    if (_state.pxialg_has_init) {
        RESPClose();
        if (_state.pxialg_buffer) {
            free(_state.pxialg_buffer);
            _state.pxialg_buffer = NULL;
        }
        _state.pxialg_has_init = false;
        rri = 0;
        rri_time_point = 0;
        rr = 0;
    }
#endif
}
