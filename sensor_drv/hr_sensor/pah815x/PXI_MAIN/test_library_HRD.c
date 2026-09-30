/* testpattern */
#include "pah8151_testpattern_HRD.h"

/* C language */
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include "pah_815x_comm.h"

/* algorithm */
#include "pah8series_api_c.h"

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

void test_library_HRD(void)
{
    int i = 0;
    int j = 0;
    uint8_t ret = 0;
    int buffer_size = 0;
    int version = 0;
    void *pBuffer = NULL;
    /*int     time_s,time_e,time_c; */
    int ch_num = NF_PPG_CHANNEL;
    float hr = 0;
    int hr_trust_level = 0;
    int8_t alg_ch[3] = { 2, 1, 0 };
    pah8series_data_t pxialg_data;

    uint8_t pah8series_set_alg_ch_order(int8_t *alg_ch, int8_t ch_nr);
    version = pah8series_version();
    LOG_PRINT("pah8series_version = %d  \n", version);
    buffer_size = pah8series_query_open_size();
    LOG_PRINT("buffer_size = %d  \n", buffer_size);

    if (!buffer_size) {
        LOG_PRINT("HRD GetMemorySize(), failed to get memory size \n");
        return;
    }

    pBuffer = (void *)malloc(buffer_size);
    if (!pBuffer) {
        return;
    }
    sensor_delay_ms(50);

    ret = pah8series_open(pBuffer);

    if (ret != MSG_SUCCESS) {
        LOG_PRINT("pah8series_open() failed, ret = %d \n", ret);
        sensor_delay_ms(50);
        free(pBuffer);
        return;
    }

    pah8series_set_param(PAH8SERIES_PARAM_IDX_GSENSOR_MODE, 1);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_PPG_CH_NUM, 3);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_HAS_IR_CH, 0);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_IS_8002, 0.0f);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_EN_ONHAND_RECONIZATION, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_PREDICTION_FEEDBACK, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FEEDBACK_LEN_PRED_SHORT, 16.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FEEDBACK_LEN_PRED_LONG, 32.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FALG_IMP, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_EN_CHANNEL_QUALITY, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_PREDICTION_SMOOTH, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_LIMIT_HR_UB, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_LIMIT_HR_UB, 220.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_LIMIT_HR_LB, 1.0f);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_LIMIT_HR_LB, 110.0f);
    pah8series_set_alg_ch_order(alg_ch, sizeof(alg_ch));

    LOG_PRINT("ARRAY_SIZE = %d\n", array_szie(PAH815x_rawdata_HRD));

    sensor_delay_ms(50);
    LOG_PRINT("ch_number %d   ", ch_num);

    for (i = 0; i < (array_szie(PAH815x_rawdata_HRD)); i++) {

        /*ch_num                       = NF_PPG_CHANNEL; */
        uint32_t touch_flag = PAH815x_rawdata_HRD[i][0];
        uint32_t time = duration_HRD[i];
        int ppg_count_per_ch = PAH815x_rawdata_HRD[i][1];
        int frame_number = framenumbers_HRD[i];
        int mems_number = PAH815x_mems_HRD[i][0];
        int32_t RAW_DATA_CH1[65] = { 0 };
        int16_t Mems_data_buf[180] = { 0 };

        for (j = 0; j < ppg_count_per_ch; j++) {
            int32_t green1 = PAH815x_rawdata_HRD[i][j + 2];
            RAW_DATA_CH1[j] = green1;
            /*LOG_PRINT(" ppg_ %d, \n  ", green1); */
        }

        for (j = 0; j < PAH815x_mems_HRD[i][0]; j++) {
            Mems_data_buf[j * 3] = PAH815x_mems_HRD[i][j * 3 + 1];
            Mems_data_buf[j * 3 + 1] = PAH815x_mems_HRD[i][j * 3 + 2];
            Mems_data_buf[j * 3 + 2] = PAH815x_mems_HRD[i][j * 3 + 3];
        }

        pxialg_data.touch_flag = touch_flag;
        pxialg_data.time = time;
        pxialg_data.ppg_data = (int32_t *)RAW_DATA_CH1;
        pxialg_data.nf_ppg_channel = ch_num;
        pxialg_data.nf_ppg_per_channel = ppg_count_per_ch / ch_num;
        pxialg_data.frame_count = frame_number;
        pxialg_data.nf_mems = mems_number;
        pxialg_data.mems_data = Mems_data_buf;
        int time_begin = (int)sensor_get_ms();
        ret = pah8series_entrance(&pxialg_data);
        int time_end = (int)sensor_get_ms();
        LOG_PRINT("cal_time %d\n", time_end - time_begin);
        if (ret == MSG_HR_READY) {

            int16_t grade = 0;
            pah8series_get_hr(&hr);
            pah8series_get_hr_trust_level(&hr_trust_level);
            pah8series_get_signal_grade(&grade);
            LOG_PRINT("hr = %f, hr_trust_level = %d, grade = %d\n", hr, hr_trust_level, grade);
        }
        else {

            switch (ret) {

                case MSG_SUCCESS:
                    DEBUG_PRINT("Algorithm entrance success. \n");
                    break;

                case MSG_ALG_NOT_OPEN:
                    DEBUG_PRINT("Algorithm is not initialized. \n");
                    break;

                case MSG_MEMS_LEN_TOO_SHORT:
                    DEBUG_PRINT("MEMS data length is shorter than PPG data length. \n");
                    break;

                case MSG_NO_TOUCH:
                    DEBUG_PRINT("PPG is no touch. \n");
                    break;

                case MSG_PPG_LEN_TOO_SHORT:
                    DEBUG_PRINT("PPG data length is too short. \n");
                    break;

                case MSG_FRAME_LOSS:
                    DEBUG_PRINT("Frame count is not continuous. \n");
                    break;
                default:
                    DEBUG_PRINT("Algorithm unhandle error = %d \n", ret);
                    break;
            }
        }
    }

    sensor_delay_ms(50);

    free(pBuffer);
    return;
}
