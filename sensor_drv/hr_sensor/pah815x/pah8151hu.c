/* Platform support */

/* C library */
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

/* pah8112_Driver */
#include "sensor_heartrate_api.h"
#include "hr_sensor_list.h"
#include "sensor_heartrate_api.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_common_interface.h"
#include "sensorhub_i2c_config.h"

#ifdef USE_HR_SENSOR_PAH8151HU
#include "pah8151hu.h"
#include "pah_815x_main.h"
#include "pah_815x_config.h"
#include "pah8151hu_down_sample.h"
#if 1
#ifdef USE_HR_ALGO
#include "pah_hrd_alg.h"
#endif
#ifdef USE_SPO2_ALGO
#include "pah_spo2_alg.h"
#endif
#if (defined USE_SDNN_ALGO) || (defined USE_HRV_ALGO)
#include "pah_hrv_alg.h"
#include "pah_shrd_alg.h"
#endif
#if (defined USE_RR_ALGO || defined USE_RRI_ALGO)
#include "pah_RR_alg_V30x.h"
#endif
#ifdef USE_HRV_SERVICE_ALGO
#include "hrv_service.h"
#include "stress_estimate.h"
#endif
#ifdef USE_BG_ALGO
#include "sensor_blood_glucose_api.h"
#endif
#ifdef USE_VP_ALGO
#include "sensor_blood_pressure_api.h"
#endif
#endif

static uint8_t pah8151hu_init_flag;
static uint8_t pah8151hu_enable_touch_flag;
static uint8_t pah8151hu_start_touch_flag;

volatile bool has_interrupt_button;
volatile bool has_interrupt_pah;

static SensorTag pah8151hu_last_device;

static ppg_data_out ppg_data;
static uint8_t ppg_work_status;
static uint8_t got_time_out;

/*
 * gsensor sample rate is 25Hz or 50Hz, so 1s acc data max is almost 50.
 * if pah hr use polling mode, max 1.2s sample data, max data is 50 * 1.2 = 60.
 * gsensor max bytes = 60 * 3 * 2 = 360.
 * hr/spo2 使用polling模式，wear_check/hrv/rr 使用中断模式(没有gsensor数据输入到算法).
 * hr/spo2 为保证ppg与acc数据时间上同步，以gsensor中断为tick，使用polling模式读取ppg数据。
 * gsensor 中断目前的配置是400ms/600ms/1200ms来一次中断。
 * 400ms/600ms 每两次中断polling一次ppg，1200ms每一次中断polling一次ppg。
 * 默认采样数据:
 * hr      20hz, 3channel, 1S 240字节
 * spo2    25hz, 2channel, 1S 200字节
 * rr/hrv  25hz, 1channel, 1S 100字节
 */
static int16_t acc_data[3 * ACC_MAX_NUM];  /* For MEMS Buffer space define */
static uint8_t acc_num = ACC_MAX_NUM;

#ifdef SUPPORT_PPG_DOWN_SAMPLE

static int16_t g_gsensor_1s_buf[3 * ACC_MAX_NUM];
static uint16_t g_gsensor_1s_cnt;

static uint32_t ppg_duration;

static ppg_downsampler_state_t downsampler;

#endif

static uint32_t sport_hr_odr;
static uint8_t original_odr_low_8bit;
static uint8_t original_odr_high_5bit;
static SensorType cur_sensor_type;

uint32_t get_ppg_sample_rate(void)
{
    SensorDevice *dev = get_current_hr_sensor_device();
    if (!dev) {
        return 0;
    }

    return dev->info->odr;
}

static uint32_t get_ppg_sample_period(SensorTag tag)
{
    SensorDevice *dev = get_sensor_device(tag);
    if ((!dev) || (dev->info->odr == 0)) {
        return 0;
    }

    return (1000 / dev->info->odr);
}

static uint32_t get_ppg_watermark(SensorTag tag)
{
    SensorDevice *dev = get_sensor_device(tag);

    switch (dev->info->odr) {
        case PPG_SAMPLE_20HZ:
            dev->info->fifo_wm = PPG_FIFO_WATERMARK_20HZ;
            break;
        case PPG_SAMPLE_25HZ:
            dev->info->fifo_wm = PPG_FIFO_WATERMARK_25HZ;
            break;
        case PPG_SAMPLE_50HZ:
            dev->info->fifo_wm = PPG_FIFO_WATERMARK_50HZ;
            break;
        case PPG_SAMPLE_100HZ:    //hrv
            dev->info->fifo_wm = PPG_FIFO_WATERMARK_100HZ;
            break;
        case PPG_SAMPLE_200HZ:    //hrv, 200hz,watermark=50, irq/250ms.
            dev->info->fifo_wm = PPG_FIFO_WATERMARK_200HZ;
            break;
        default:
            break;
    }

    return dev->info->fifo_wm;
}

static void recover_ppg_odr(SensorDevice *dev)
{
    pah_reg *reg_arr = NULL;
    uint32_t i, size = 0;

    if (dev->tag == TAG_OFFBODY || (!original_odr_low_8bit && !original_odr_high_5bit)) {
        return;
    }

    switch (dev->tag) {
        case TAG_HEART:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_1_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_1;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_1);
            break;
        case TAG_SPO2:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_4_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_4;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_4);
            break;
        case TAG_PRESSURE:
        case TAG_RR:
        case TAG_RRI:
        case TAG_GLU:
        case TAG_BP:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_2_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_2;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_2);
            break;
        case TAG_HRV:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_6_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_6;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_6);
            break;
        default:
            break;
    }

    if (!reg_arr || !size) {
        return;
    }

    for (i = 0; i < size - 1; i++) {
        if (reg_arr[i][0] == 0x73 && reg_arr[i + 1][0] == 0x74) {
            reg_arr[i][1] = original_odr_low_8bit;
            reg_arr[i + 1][1] = original_odr_high_5bit;
            original_odr_low_8bit = 0;
            original_odr_high_5bit = 0;
            break;
        }
    }
}

static int set_ppg_odr(SensorDevice *dev, uint32_t odr)
{
    pah_reg *reg_arr = NULL;
    uint32_t i, size, valid_odr = 0, tmp_odr = odr;
    uint8_t low_8bit, high_5bit;

    switch (dev->tag) {
        case TAG_HEART:
        case TAG_OFFBODY:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_1_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_1;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_1);
            break;
        case TAG_SPO2:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_4_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_4;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_4);
            break;
        case TAG_PRESSURE:
        case TAG_RR:
        case TAG_RRI:
        case TAG_GLU:
        case TAG_BP:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_2_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_2;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_2);
            break;
        case TAG_HRV:
            dev->info->odr = PAH_815X_REG_PPG_ENABLE_6_ODR;
            reg_arr = (pah_reg *)PAH_815X_REG_PPG_ENABLE_6;
            size = get_reg_ppg_cnt(PAH815X_REG_SETTING_6);
            break;
        default:
            break;
    }

    if (reg_arr) {
        if (dev->tag == TAG_OFFBODY) {
            tmp_odr = PPG_SAMPLE_20HZ;
        }
        switch (tmp_odr) {
            case PPG_SAMPLE_20HZ:
                low_8bit = 0x40;
                high_5bit = 0x06;
                valid_odr = 1;
                break;
            case PPG_SAMPLE_25HZ:
                low_8bit = 0x00;
                high_5bit = 0x05;
                valid_odr = 1;
                break;
            case PPG_SAMPLE_50HZ:
                low_8bit = 0x80;
                high_5bit = 0x02;
                valid_odr = 1;
                break;
            case PPG_SAMPLE_100HZ:
                low_8bit = 0x40;
                high_5bit = 0x01;
                valid_odr = 1;
                break;
            case PPG_SAMPLE_200HZ:
                low_8bit = 0xA0;
                high_5bit = 0x00;
                valid_odr = 1;
                break;
            default:
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown odr:%d!", __func__, odr);
                break;
        }
    }

    if ((valid_odr) && (reg_arr)) {
        for (i = 0; i < size - 1; i++) {
            if (reg_arr[i][0] == 0x73 && reg_arr[i + 1][0] == 0x74) {
                original_odr_low_8bit = reg_arr[i][1];
                original_odr_high_5bit = reg_arr[i + 1][1];
                reg_arr[i][1] = low_8bit;
                reg_arr[i + 1][1] = high_5bit;
                break;
            }
        }

        dev->info->odr = tmp_odr;
    }

    return IOT_ERR_S_SUCCESS;
}

#ifdef USE_HR_ALGO
static uint8_t hr_out;
static uint8_t hr_trust_level_out;

static void reset_hr_data(void)
{
    hr_out = 0;
    hr_trust_level_out = 0;
    ppg_work_status = 0;
}
#endif

#if (defined USE_SDNN_ALGO) || (defined USE_HRV_ALGO)
static float HRV_out;
static uint8_t HRV_withHR;
static float HRV_singal_quality;
static uint8_t got_HRV;
static uint8_t HRV_Anomaly;
static uint8_t got_hrv;
static uint8_t hrv_hr_out;
static uint8_t hrv_hr_trust_level_out;

static void reset_hrv_data(void)
{
    HRV_out = 0.0f;
    HRV_withHR = 0.0f;
    HRV_singal_quality = 0.0f;
    got_HRV = 0;
    HRV_Anomaly = 0;
    got_hrv = 0;
    got_time_out = 0;
    ppg_work_status = 0;
    hrv_hr_out = 0;
    hrv_hr_trust_level_out = 0;
#ifdef SUPPORT_PPG_DOWN_SAMPLE
    g_gsensor_1s_cnt = 0;
    ppg_duration = 0;
#endif
}
#endif
#if (defined USE_RR_ALGO || defined USE_RRI_ALGO)
static int RR_out_2;
static float RRI_out_2;

static void reset_rr_data(void)
{
    RR_out_2 = 0;
    RRI_out_2 = 0.0f;
    ppg_work_status = 0;
}
#endif
#ifdef USE_SPO2_ALGO
static void reset_spo2_data(void)
{
    got_time_out = 0;
    ppg_work_status = 0;
}
#endif

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static int32_t pah8151huOpen(SensorDevice *dev);
static int32_t pah8151huClose(SensorDevice *dev);

static int pah8151hu_is_irq_mode(SensorDevice *dev)
{
    int ret = 0;

    if (dev->tag == TAG_OFFBODY || dev->tag == TAG_RR || dev->tag == TAG_RRI || dev->tag == TAG_PRESSURE || dev->tag == TAG_GLU || dev->tag == TAG_BP) {
        ret = 1;
    }

    return ret;
}

static int pah8151hu_need_gsensor_data(SensorDevice *dev)
{
    int ret = 0;

    switch (dev->tag) {
        case TAG_HEART:
        case TAG_SPO2:
        case TAG_HRV:
            ret = 1;
            break;
        default:
            break;
    }

    return ret;
}

int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static void pah8151hu_stop_algo(SensorTag tag)
{
    pah_sensor_stop();

    switch (tag) {
        case TAG_OFFBODY:
            break;
        case TAG_GLU:
        case TAG_BP:
            break;
        case TAG_HEART:
#ifdef USE_HR_ALGO
            hr_algorithm_close();
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            spo2_algorithm_close();
#endif
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            rr_2_algorithm_close();
            hrv_stress_uninit();
#elif (defined USE_SDNN_ALGO)
            hrv_algorithm_close();
#endif
            break;
        case TAG_RR:
        case TAG_RRI:
#if (defined USE_RR_ALGO || defined USE_RRI_ALGO)
            rr_2_algorithm_close();
#endif
            break;
        case TAG_HR_CALIBRATE:
            break;
        case TAG_HRV:
#ifdef USE_HRV_ALGO
            hrv_algorithm_close();
            if (get_cur_sensor_type() != AsrBgPpgHrv) {
                shrd_algorithm_close();
            }
#endif
            break;
        case TAG_HR_LEAK:
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }
}

/*
 * 心率PPG采样改为polling模式，与gsensor数据保持时间同步。
 * 用gsensor中断作为tick来读ppg数据，相当于将心率改成轮询模式。
 * 佩戴监测还是中断模式。
 * gsensor目前的中断有400ms、600ms、1200ms三种上报周期。
 * 心率按800/1200ms周期来轮询，即当400/600ms时，每两个中断读一次ppg数据，1200ms时每次中断读一次数据。
 * 心率打开sensor后，gsensor的第一次中断不能保证时间同步，所以这时候采集ppg数据丢掉。
 */
static void pah8151hu_start_algo(SensorTag tag)
{
    switch (tag) {
        case TAG_OFFBODY:
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_TOUCH_ONLY, PAH815X_REG_SETTING_1, PPG_WATERMARK /*interrupt_report_num*/, 50 /*sample_period*/);
            break;
        case TAG_HEART:
#ifdef USE_HR_ALGO
            reset_hr_data();

#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_POLLING, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_1, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_POLLING, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_1, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
            hr_algorithm_init();
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            reset_spo2_data();

#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_POLLING, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_4, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_POLLING, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_4, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
            spo2_algorithm_close();
#endif
            break;
        case TAG_GLU:
#ifdef USE_BG_ALGO
#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
#endif
            break;
        case TAG_BP:
#ifdef USE_VP_ALGO
#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
#endif
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            body_info_t body_info;
            sensor_get_body_info(&body_info);
            hrv_stress_init(NULL, NULL, body_info.sex, body_info.age);

            reset_rr_data();

#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
            rr_2_algorithm_close();
#elif (defined USE_SDNN_ALGO)
            reset_hrv_data();

#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
            hrv_algorithm_close();
#endif
            break;
        case TAG_RR:
        case TAG_RRI:
#if (defined USE_RR_ALGO || defined USE_RRI_ALGO)
            reset_rr_data();

#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_DRI, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_2, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
            rr_2_algorithm_close();
#endif
            break;
        case TAG_HR_CALIBRATE:
            break;
        case TAG_HRV:
#ifdef USE_HRV_ALGO
            reset_hrv_data();
#ifdef SUPPORT_PPG_DOWN_SAMPLE
            if (get_cur_sensor_type() != AsrBgPpgHrv) {
                ppg_downsampler_init(&downsampler);
            }
#endif
#if defined(PPG_MODE_ONLY)
            pah_sensor_start(PAH815X_WORK_POLLING, PAH815X_INIT_ALWAYS_PPG, PAH815X_REG_SETTING_6, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#else
            pah_sensor_start(PAH815X_WORK_POLLING, PAH815X_INIT_AUTO_MODE, PAH815X_REG_SETTING_6, get_ppg_watermark(tag) /*interrupt_report_num*/, get_ppg_sample_period(tag) /*sample_period*/);
#endif
            hrv_algorithm_close();
            //ppg 测量静态心率
            if (get_cur_sensor_type() != AsrBgPpgHrv) {
                shrd_algorithm_init();
            }
#endif
            break;
        case TAG_HR_LEAK:
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }
}

static int pah8151hu_init_sensor(SensorTag tag)
{
    int ret = -1;

    switch (tag) {
        case TAG_OFFBODY:
        case TAG_HEART:
        case TAG_SPO2:
        case TAG_PRESSURE:
        case TAG_RR:
        case TAG_RRI:
        case TAG_HRV:
        case TAG_GLU:
        case TAG_HR_CALIBRATE:
        case TAG_BP:
            ret = pah_sensor_init();
            if (ret) {
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : pah8151hu int fail!", __func__);
                break;
            }
#if ENABLE_CAP_TOUCH_DETECT
            pah815x_cap_th_init();
#endif
            break;
        case TAG_HR_LEAK:
            if (get_hr_sensor_model(HR_SENSOR_PAH8151HU)) {
                ret = 0;
            }
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }

    return ret;
}

int pah8151hu_i2c_write(uint8_t addr, const uint8_t *data, size_t size)
{
    int ret;

    ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, I2C_SLAVE_ID, addr, (uint8_t *)data, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);

        sensor_i2c_recovery(TAG_HEART);

        ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, I2C_SLAVE_ID, addr, (uint8_t *)data, size);
        if (ret != IOT_ERR_SUCCESS) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error again!", __func__);
        }
    }

    return ret;
}

int pah8151hu_i2c_read(uint8_t addr, uint8_t *data, size_t size)
{
    int ret;

    ret = sensor_i2c_read(HR_SENSOR_I2C_INDEX, I2C_SLAVE_ID, addr, data, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);

        sensor_i2c_recovery(TAG_HEART);

        ret = sensor_i2c_read(HR_SENSOR_I2C_INDEX, I2C_SLAVE_ID, addr, data, size);
        if (ret != IOT_ERR_SUCCESS) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error again!", __func__);
        }
    }

    return ret;
}

static int pah8151hu_convert_raw_data(SensorDevice *dev, hr_sensor_raw_data_t *raw_data)
{
    int ret = IOT_ERR_S_FAILURE;

    if (hr_sensor_power_flag && get_ppg_data_ready()) {
        ppg_data_out *data = (ppg_data_out *)(dev->data_buf);
        raw_data->buf = data->ppg_raw_data;
        raw_data->count = data->ch_num * data->sample_num_per_ch;
        raw_data->ch_num = data->ch_num;
        ret = IOT_ERR_SUCCESS;
    }

    return ret;
}

static int32_t pah8151hu_get_ppg_data(SensorDevice *dev)
{
    if (hr_sensor_power_flag) {
        has_interrupt_pah = true;

        pah_interrupt_handle(dev->new_timestamp);
        pah_sensor_task();
        ppg_data = get_ppg_data_out();
#ifdef GSENSER_DATA
        if (!get_ppg_data_ready() && !pah8151hu_is_irq_mode(dev)) {
/*
 * polling mode, gsensor第一次来中断，无法保证数据时间同步。
 * 所以心率sensor初始化后第一次 polling，将ppg和acc数据都扔掉。
 * 以此保证后面的ppg和acc数据可以时间同步。
 */
            uint32_t tmp_acc_num = get_gsensor_data_count_from_hr_ring_buf();
            if (tmp_acc_num > 0) {
                uint32_t drop_size = tmp_acc_num * sizeof(uint16_t);
                drop_gsensor_data_in_hr_ring_buf(drop_size);
            }

            goto exit;
        }
#endif
        if (get_ppg_data_ready()) {
#ifdef GSENSER_DATA
            uint32_t tmp_acc_num = get_gsensor_data_count_from_hr_ring_buf() / 3;
            if (tmp_acc_num > ACC_MAX_NUM) {
                uint32_t drop_size = (tmp_acc_num - ACC_MAX_NUM) * 3 * sizeof(uint16_t);
                drop_gsensor_data_in_hr_ring_buf(drop_size);
                tmp_acc_num = ACC_MAX_NUM;
            }
            acc_num = tmp_acc_num;
            get_gsensor_data_from_hr_ring_buf(acc_num * 3, (char *)acc_data);

            //心率算法要求MEMS数据大于等于PPG数据，如不满足，复制MEMS最后一组xyz数据补齐。gsensor与ppg采样率相等时会出现这种情况。
            if (tmp_acc_num < ppg_data.sample_num_per_ch && dev->tag != TAG_HRV) {
                acc_num = ppg_data.sample_num_per_ch;
                int x = acc_data[tmp_acc_num * 3 - 3];
                int y = acc_data[tmp_acc_num * 3 - 2];
                int z = acc_data[tmp_acc_num * 3 - 1];
                int16_t *p = &acc_data[tmp_acc_num * 3];
                for (uint32_t i = 0; i < ppg_data.sample_num_per_ch - tmp_acc_num; i++) {
                    *p++ = x;
                    *p++ = y;
                    *p++ = z;
                }
            }
#ifdef SUPPORT_PPG_DOWN_SAMPLE
            if (TAG_HRV == dev->tag && get_cur_sensor_type() == AsrPpgHrv) {
                gsensor_save(acc_data, acc_num, g_gsensor_1s_buf, &g_gsensor_1s_cnt);
            }
#endif
#endif
#ifdef DEBUG_PPG_DATA
            if (hr_sensor_power_flag & (1 << dev->tag)) {
                fill_debug_data(dev, (void *)&ppg_data, (void *)acc_data, acc_num, 0);
            }
#endif
        }

#ifdef SUPPORT_PPG_DOWN_SAMPLE
        if (TAG_HRV == dev->tag && get_ppg_data_ready() && get_cur_sensor_type() == AsrPpgHrv) {
            ppg_downsampler_process(&downsampler, (uint32_t *)ppg_data.ppg_raw_data, ppg_data.sample_num_per_ch, ppg_data.duration, NULL, NULL);
            ppg_duration += ppg_data.duration;
        }
#endif
        if (TAG_OFFBODY == dev->tag || get_ppg_data_ready()) {
            if (get_ppg_data_ready() && (!(hr_sensor_power_flag & (1 << dev->tag)))) {
                clear_ppg_data_ready();
            }

            set_touch_result((ppg_data.is_touched == 1 ? 1 : 0));
            update_wear_status_to_ap(dev, false);
        }
exit:
        dev->data_buf = &ppg_data;

        return 0;
    }

    return -1;
}

static bool pah8151hu_raw_data_input_algo(SensorDevice *dev)
{
    bool ret = true;

    ppg_data_out *data = (ppg_data_out *)(dev->data_buf);

    switch (dev->tag) {
        case TAG_OFFBODY:
            break;
        case TAG_HEART:
#ifdef USE_HR_ALGO
            ret = hr_data_into_hr_algo(data, acc_data, acc_num, &hr_out, &hr_trust_level_out, &ppg_work_status);
            set_hr_result(hr_out);
            set_hr_level_result(hr_trust_level_out);
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            ret = spo2_data_into_spo2_algo(data, acc_data, acc_num, &got_time_out, &ppg_work_status);
#endif
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            ret = rr_data_into_rr_algo(data, acc_data, acc_num, &RR_out_2, &RRI_out_2, &ppg_work_status);
#if 0
            uint32_t index = (acc_num - 1) * 3;
            uint32_t acc = acc_data[index] * acc_data[index] + acc_data[index + 1] * acc_data[index + 1] + acc_data[index + 2] * acc_data[index + 2];
            acc = (uint32_t)(sqrt(acc));
#endif
            if (((uint32_t)RRI_out_2) > 0) {
                StressAssess hrv_stress_result = { 0 };
                stress_sensor_data_t stress_data;
                stress_data.acc = 0;
                stress_data.rri = RRI_out_2;
                stress_data.timestamp = sensor_get_ms();

                HRV_Data_In(stress_data, &hrv_stress_result);
                if (hrv_stress_result.StressIndex > 0) {
                    set_hrv_stress_result(hrv_stress_result.StressIndex);
                    set_arr_result(hrv_stress_result.ARR);
                }
            }
#elif (defined USE_SDNN_ALGO)
            ret = hrv_data_into_hrv_algo(data, acc_data, acc_num, &HRV_out, &HRV_withHR, &HRV_singal_quality, &HRV_Anomaly, &got_hrv, &got_time_out, &ppg_work_status);
/*            hr_sensor_result[0] = HRV_withHR; */
            set_hrv_stress_result((int)HRV_out);
#endif
            break;
        case TAG_RR:
        case TAG_RRI:
#if (defined USE_RR_ALGO || defined USE_RRI_ALGO)
            ret = rr_data_into_rr_algo(data, acc_data, acc_num, &RR_out_2, &RRI_out_2, &ppg_work_status);
            if (dev->tag == TAG_RR) {
                set_rr_result(RR_out_2);
            }
            else if (dev->tag == TAG_RRI) {
                set_rri_result((int)RRI_out_2);
            }
#endif
            break;
        case TAG_HRV:
#ifdef USE_HRV_ALGO
            if (get_cur_sensor_type() == AsrPpgHrv) {
#ifdef SUPPORT_PPG_DOWN_SAMPLE
                if (downsampler.buffer_index >= PPG_BUFFER_TARGET_SIZE) {
                    data->ppg_raw_data = (uint8_t *)(downsampler.buffer);
                    data->sample_num_per_ch = downsampler.buffer_index;
                    data->duration = ppg_duration;
                    //只采集ppg数据，不做算法处理，算法后续由epi提供，压力算法由TAG_PRESSURE计算出值。单通道绿光静态心率算法。
                    ret = hr_data_into_shr_algo(data, g_gsensor_1s_buf, g_gsensor_1s_cnt / 3, &hrv_hr_out, &hrv_hr_trust_level_out, &ppg_work_status);
                    set_hr_result((int)hrv_hr_out);
                    set_hr_level_result((int)hrv_hr_trust_level_out);

                    downsampler.buffer_index = 0;
                    g_gsensor_1s_cnt = 0;
                    ppg_duration = 0;
                }
#else
                if (get_ppg_data_ready()) {
                    clear_ppg_data_ready();
                }
#endif
            }
            else if (get_cur_sensor_type() == AsrBgPpgHrv) {
                ret = hrv_data_into_hrv_algo(data, acc_data, acc_num, &HRV_out, &HRV_withHR, &HRV_singal_quality, &HRV_Anomaly, &got_hrv, &got_time_out, &ppg_work_status);
                set_sdnn_result((uint8_t)HRV_out);
            }
#endif
            break;
        case TAG_GLU:
#ifdef USE_BG_ALGO
            if (get_ppg_data_ready()) {
                sensor_algo_blood_glucose_process_api(AsrPpgBg, NULL, 0);
                clear_ppg_data_ready();
            }
#endif
            break;
        case TAG_BP:
#ifdef USE_VP_ALGO
            if (get_ppg_data_ready()) {
                sensor_algo_blood_pressure_process_api(cur_sensor_type, NULL, 0);
                clear_ppg_data_ready();
            }
#endif
            break;
        default:
            break;
    }

    memset(data, 0, sizeof(ppg_data_out));

    return ret;
}

static int32_t pah8151huInit(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (pah8151hu_init_flag == 0) {
        ret = pah8151hu_init_sensor(dev->tag);
        if (ret) {
            return IOT_ERR_S_FAILURE;
        }

        sensor_set_gpio_direction(dev->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(dev->info->hardware_info->gpio_irq_1, dev->info->hardware_info->int_polarity, (Sensor_Int_Handler)hr_sensor_irq_handler);

        pah8151hu_init_flag = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t pah8151huClose(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (pah8151hu_last_device != dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    pah8151hu_last_device = TAG_UNKNOW;
    hr_sensor_power_flag &= ~(1 << dev->tag);

#ifdef GSENSER_DATA
    if (pah8151hu_need_gsensor_data(dev)) {
        set_start_gsensor_data_to_hr_sensor_flag(0);
        set_gsensor_irq_count(0);
    }
#endif

    if (pah8151hu_is_irq_mode(dev)) {
        sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, false);
    }

    pah8151hu_stop_algo(dev->tag);
    recover_ppg_odr(dev);
    memset(&ppg_data, 0, sizeof(ppg_data));

#ifdef DEBUG_PPG_DATA
    finish_debug_data(dev);
#endif

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : close sensor [%d] sport status [%d] need rri [%d]!", __func__, dev->tag, sensor_get_sport_status(), get_sleep_need_rri());

    if (sensor_get_sport_status() && dev->tag != TAG_HEART) {
        set_ppg_odr(get_sensor_device(TAG_HEART), sport_hr_odr);
        return pah8151huOpen(get_sensor_device(TAG_HEART));
    }

    if (hr_sensor_power_flag == 0 && get_sleep_need_rri() && dev->tag != TAG_RRI) {
        return pah8151huOpen(get_sensor_device(TAG_RRI));
    }

    if (hr_sensor_power_flag == 0 && pah8151hu_enable_touch_flag == 1 && !get_sleep_need_rri()) {
        set_ppg_odr(get_sensor_device(TAG_OFFBODY), PPG_SAMPLE_20HZ);
        return pah8151huOpen(get_sensor_device(TAG_OFFBODY));
    }

    return IOT_ERR_SUCCESS;
}

static int32_t pah8151huOpen(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : open sensor [%d] last device [%d] power [%d]!", __func__, dev->tag, pah8151hu_last_device, hr_sensor_power_flag);

    //最后一位表示佩戴状态，中断模式下佩戴状态保存在全局变量，只有触发中断时才更新该值。不clear这一状态位。
    reset_hr_sensor_result();
    /*avoid no call close() when app exit. */
    if (hr_sensor_power_flag && pah8151hu_last_device != dev->tag && pah8151hu_last_device != TAG_UNKNOW) {
        hr_sensor_power_flag |= (1 << dev->tag);
        pah8151hu_enable_touch_flag = 0;
        pah8151huClose(get_sensor_device(pah8151hu_last_device));
    }

    if (pah8151hu_last_device == dev->tag) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] already open!", __func__, dev->tag);
        return IOT_ERR_SUCCESS;
    }

    if (pah8151hu_last_device != TAG_UNKNOW && pah8151hu_last_device != TAG_OFFBODY) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] open fail! sensor [%d] is open!", __func__, dev->tag, pah8151hu_last_device);
        goto error;
    }

    if (hr_sensor_power_flag && pah8151hu_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    ret = pah8151hu_init_sensor(dev->tag);
    if (ret) {
        goto error;
    }

    hr_sensor_power_flag |= (1 << dev->tag);
    pah8151hu_last_device = dev->tag;

    set_cur_heart_rate_sensor(dev->tag);

    if (pah8151hu_is_irq_mode(dev)) {
        sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, true);
    }

    pah8151hu_start_algo(dev->tag);

#ifdef GSENSER_DATA
    if (pah8151hu_need_gsensor_data(dev)) {
        set_gsensor_irq_count(0);
        memset(acc_data, 0, sizeof(acc_data));
        acc_num = ACC_MAX_NUM;

        set_start_gsensor_data_to_hr_sensor_flag(1);
    }
#endif

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

void pah8151hu_algo_process(SensorType type, SensorDevice *dev)
{
    if (dev != NULL) {
        if (hr_sensor_power_flag & (1 << dev->tag)) {
            cur_sensor_type = type;
            bool ret = pah8151hu_raw_data_input_algo(dev);
            if (ret && heartrate_algo_result_cb != NULL) {
                if (dev->tag == TAG_OFFBODY) {
                    update_wear_status_to_ap(dev, true);
                }
                else if (is_valid_hr_result()) {
                    /* pah8112es spo2 value == 0 is invalid result. spo2 and static hr is reported together, static hr result is earlier than spo2. */
                    if (dev->tag == TAG_SPO2 && hr_sensor_result[1] == 0) {
                        return;
                    }

                    heartrate_algo_result_cb(type, (void *)get_hr_sensor_result());
                }
                reset_hr_sensor_result();
            }
        }
    }
}

void pah8151hu_algo_stop(SensorType type)
{
    (void)type;
}

static int32_t pah8151huControl(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    hr_sensor_raw_data_t *raw_data;
    uint32_t *param = (uint32_t *)arg;

    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_ODR_CONFIG:
            if (dev->tag == TAG_HEART) {
                sport_hr_odr = *param;
            }
            ret = set_ppg_odr(dev, *param);
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_POWER:
            if (*param) {
                if (dev->tag == TAG_OFFBODY) {
                    pah8151hu_start_touch_flag = 1;
                    pah8151hu_enable_touch_flag = 1;
                }

                ret = pah8151huOpen(dev);
            }
            else {
                if (dev->tag == TAG_OFFBODY) {
                    pah8151hu_start_touch_flag = 0;
                    pah8151hu_enable_touch_flag = 0;
                }
                else if (pah8151hu_start_touch_flag == 1) {
                    pah8151hu_enable_touch_flag = 1;
                }

                ret = pah8151huClose(dev);
            }

            break;
        case SENSOR_CTRL_SELF_TEST:

            break;
        case SENSOR_CTRL_GET_INT_STATUS:

            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:

            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_ALGO_INIT:
            heartrate_algo_result_register(arg);
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            pah8151hu_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            pah8151hu_algo_stop(*(SensorType *)arg);
            break;
        case SENSOR_CTRL_GET_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            *((uint32_t *)arg) = dev->info->sensor_support_info;
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            get_hr_sensror_power_info(arg, hr_sensor_power_flag, dev->tag);
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
#if ENABLE_CAP_TOUCH_DETECT
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            pah8151hu_exec_calibration(arg);
#endif
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
#if ENABLE_CAP_TOUCH_DETECT
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            pah8151hu_set_calibration_data(arg);
#endif
            break;
        case SENSOR_CTRL_LAB_TEST_MODE:
            ret = pah8151hu_factory_test((*param) & 0xff);
            hr_sensor_result[0] = 0;
            hr_sensor_result[1] = 0;
            hr_sensor_result[2] = 0;
            hr_sensor_result[3] = ret;
            heartrate_algo_result_cb(((*param) >> 16), (void *)get_hr_sensor_result());
            break;
        case SENSOR_CTRL_GET_RAW_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            raw_data = (hr_sensor_raw_data_t *)arg;
            ret = pah8151hu_convert_raw_data(dev, raw_data);
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps pah8151hu_ops = {
    .init = pah8151huInit,
    .io_read_data = pah8151hu_get_ppg_data,
    .control = pah8151huControl,
};

static const SensorHardWareInfo pah8151hu_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = I2C_SLAVE_ID,
    .pin_conf_index = 1,
    .gpio_irq_1 = HR_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 0,
    .chip_id = 0x11,
};

static SensorInfo pah8151hu_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_FIFO_MODE,
    .hardware_info = &pah8151hu_hw_info,
    .sensor_support_info = 0x4FF,    /*bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode. */
    .sensor_model = HR_SENSOR_PAH8151HU,
};

SensorDevice pah8151hu_hr = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "pah8151hu",
    .irq_cb_flag = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_spo2 = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_SPO2,
    .name = "pah8151hu",
    .irq_cb_flag = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_glu= {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_GLU,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_GLU_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_bp= {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_BP,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_BP_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_offbody = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_press = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_PRESSURE,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_rr = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_RR,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_RR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_rri = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_RRI,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_RRI_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_cali = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HR_CALIBRATE,
    .name = "pah8151hu",
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_hrv = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HRV,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRV_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
};

SensorDevice pah8151hu_leak = {
    .ops = &pah8151hu_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HR_LEAK,
    .name = "pah8151hu",
    .irq_cb_flag = SENSOR_HR_SENSOR_LEAK_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8151hu_info,
    .polling_timer = NULL,
};

#endif
