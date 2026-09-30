/* algorithm */
#include "pah8series_api_c.h"
/* testpattern */
#include "pah8112_testpattern_HRD.h"
/* platform */
#include <stdlib.h>
#include "pah_comm.h"
#include <math.h>

/* pah8112_Driver */
#include "pah_comm.h"
#include "pah_driver_types.h"
#include "pah_driver.h"
#include "pah8series_config.h"

#define array_szie(arr) (sizeof(arr) / sizeof(arr[0]))

/*============================================================================ */
/* PUBLIC FUNCTION DEFINITIONS */
/*============================================================================ */
/*#define LOG_FLOAT_MARKER "%d.%03d" */

/**
 * @brief Macro for dissecting a float number into two numbers (integer and residuum).
 */
/*#define LOG_FLOAT(val) (int32_t)(val),                                     \
                          (int32_t)(((val > 0) ? (val) - (int32_t)(val)       \
                          : (int32_t)(val) - (val))*1000) */

void test_library_HRD(void)
{
    int i = 0;
    int j = 0;
    uint8_t ret = 0;
    int buffer_size = 0;
    void *pBuffer = NULL;
    /*int     time_s,time_e,time_c; */
    int ch_num = 1;
    static float hr = 0.0f;
    pah8series_data_t pxialg_data;

    /*NRF_LOG_FLUSH(); */

    buffer_size = pah8series_query_open_size();
    printf("buffer_size = %d  \n", buffer_size);

    if (!buffer_size) {
        printf("HRVGetMemorySize(), failed to get memory size \n");
        return;
    }

    pBuffer = (void *)malloc(buffer_size);
    if (!pBuffer) {
        return;
    }

    sensor_delay_ms(50);

    ret = pah8series_open(pBuffer);

    if (ret != MSG_SUCCESS) {
        printf("pah8series_open() failed, ret = %d \n", ret);
        free(pBuffer);
        return;
    }
    /*NRF_LOG_FLUSH(); */
    printf("pah8series_version = %d \n", pah8series_version());
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_GSENSOR_MODE, (float)ALG_GSENSOR_MODE);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_GSENSOR_MODE, LOG_FLOAT(ALG_GSENSOR_MODE));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_PPG_CH_NUM, (float)ch_num);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_PPG_CH_NUM, LOG_FLOAT(ch_num));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_HAS_IR_CH, (float)PPG_IR_CH_NUM);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_HAS_IR_CH, LOG_FLOAT(PPG_IR_CH_NUM));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_EN_ONHAND_RECONIZATION, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_FLAG_EN_ONHAND_RECONIZATION, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_PREDICTION_FEEDBACK, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_FLAG_PREDICTION_FEEDBACK, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);
    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FALG_IMP, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_FALG_IMP, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_EN_CHANNEL_QUALITY, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_FLAG_EN_CHANNEL_QUALITY, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_PREDICTION_SMOOTH, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_FLAG_PREDICTION_SMOOTH, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_SMOOTH_TRUST_LEVEL_TH, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_SMOOTH_TRUST_LEVEL_TH, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    pah8series_set_param(PAH8SERIES_PARAM_IDX_SET_FLAG_MEMS_3_SEP, 1.0f);
    printf("Param[%02d] = "LOG_FLOAT_MARKER " \n", PAH8SERIES_PARAM_IDX_SET_FLAG_MEMS_3_SEP, LOG_FLOAT(1.0f));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(100);

    printf("ARRAY_SIZE = %d\n", array_szie(PAH8112_rawdata_HRD));
    /*NRF_LOG_FLUSH(); */
    sensor_delay_ms(50);

    for (i = 0; i < (array_szie(PAH8112_rawdata_HRD)); i++) {

        uint32_t touch_flag = PAH8112_rawdata_HRD[i][0];
        uint32_t time = duration_HRD[i];
        int ppg_count_per_ch = PAH8112_rawdata_HRD[i][1];
        int frame_number = framenumbers_HRD[i];
        int mems_number = PAH8112_mems_HRD[i][0];
        int32_t RAW_DATA_CH1[20] = { 0 };
        int16_t Mems_data_buf[100] = { 0 };

        for (j = 0; j < ppg_count_per_ch; j++) {
            uint32_t green1 = PAH8112_rawdata_HRD[i][j + 2];
            RAW_DATA_CH1[j] = green1;
        }

        for (j = 0; j < PAH8112_mems_HRD[i][0]; j++) {
            Mems_data_buf[j * 3] = PAH8112_mems_HRD[i][j * 3 + 1];
            Mems_data_buf[j * 3 + 1] = PAH8112_mems_HRD[i][j * 3 + 2];
            Mems_data_buf[j * 3 + 2] = PAH8112_mems_HRD[i][j * 3 + 3];
        }

        pxialg_data.touch_flag = touch_flag;
        pxialg_data.time = time;
        pxialg_data.ppg_data = (int32_t *)RAW_DATA_CH1;
        pxialg_data.nf_ppg_channel = ch_num;
        pxialg_data.nf_ppg_per_channel = ppg_count_per_ch;
        pxialg_data.frame_count = frame_number;
        pxialg_data.nf_mems = mems_number;
        pxialg_data.mems_data = Mems_data_buf;

        ret = pah8series_entrance(&pxialg_data);

        /*printf("ret = %d\n", ret); */

        if (ret == MSG_HR_READY) {
            /*NRF_LOG_FLUSH(); */
            int hr_trust_level = 0;
            int16_t grade = 0;
            pah8series_get_hr(&hr);
            pah8series_get_hr_trust_level(&hr_trust_level);
            pah8series_get_signal_grade(&grade);
            sensor_delay_ms(50);
            printf("hr = %d, hr_trust_level = %d, grade = %d \n", (int)hr, hr_trust_level, grade);
            /*NRF_LOG_FLUSH(); */
        }
        else {

            /*NRF_LOG_FLUSH(); */
            sensor_delay_ms(50);

            switch (ret) {

                case MSG_SUCCESS:
                    printf("Algorithm entrance success. \n");

                    break;
                case MSG_ALG_NOT_OPEN:
                    printf("Algorithm is not initialized. \n");

                    break;
                case MSG_MEMS_LEN_TOO_SHORT:
                    printf("MEMS data length is shorter than PPG data length. \n");

                    break;
                case MSG_NO_TOUCH:
                    printf("PPG is no touch. \n");

                    break;
                case MSG_PPG_LEN_TOO_SHORT:
                    /*printf("PPG data length is too short. \n"); */
                    break;
                case MSG_FRAME_LOSS:
                    printf("Frame count is not continuous. \n");

                    break;
                default:
                    printf("Algorithm unhandle error = %d \n", ret);
                    /*NRF_LOG_FLUSH(); */
                    break;
            }
        }
    }

    sensor_delay_ms(50);
    /*NRF_LOG_FLUSH(); */
    free(pBuffer);
    return;
}
