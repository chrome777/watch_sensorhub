// Platform support

// C library
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "sensorhub_common_interface.h"
#include "sensorhub_i2c_config.h"
// pah8112_Driver
#include "pah_driver.h"
#include "pah_8112_internal.h"
#include "pah_comm.h"
#include "pah_driver_types.h"
#include "pah8series_config.h"
#include "pah_hrd_function.h"
#include "pah_spo2_function.h"
#include "pah_vp_function.h"
#include "pah_stress_function.h"
#include "pah_rr_function.h"
#include "pah_hrv_function.h"
#include "hr_sensor_list.h"
#include "pah_rri_function.h"
#include "pah8112es.h"
#include "sensor_heartrate_api.h"
#ifdef USE_HRV_SERVICE_ALGO
#include "hrv_service.h"
#include "stress_estimate.h"
#endif

#ifdef USE_HR_SENSOR_PAH8112

static uint8_t pah8112es_init_flag;
static uint8_t pah8112es_enable_touch_flag;
static uint8_t pah8112es_start_touch_flag;
static uint64_t last_timestamp;

volatile bool has_interrupt_button;
volatile bool has_interrupt_pah;

static SensorTag pah8112es_last_device = TAG_UNKNOW;

pah_ppg_data_t ppg_data = { 0 };

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static int32_t pah8112esOpen(SensorDevice *dev);
static int32_t pah8112esClose(SensorDevice *dev);

int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static void pah8112es_stop_algo(SensorTag tag)
{
    switch (tag) {
        case TAG_HEART:
#ifdef USE_HR_ALGO
            pah8series_ppg_HRD_stop();
            hrd_alg_task(NULL);
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            pah8series_ppg_SPO2_stop();
            spo2_alg_task(NULL);
#endif
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            pah8series_ppg_RRI_stop();
            rri_alg_task(NULL);
#endif
            break;
        case TAG_OFFBODY:
            pah8series_ppg_HRD_stop();
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            pah8series_ppg_RRI_stop();
            rri_alg_task(NULL);
            hrv_stress_uninit();
#elif (defined USE_SDNN_ALGO)
            pah8series_ppg_STRESS_stop();
            stress_alg_task(0, NULL);
#endif
            break;
        case TAG_BP:
#ifdef USE_VP_ALGO
            pah8series_ppg_VP_stop();
            vp_alg_task(NULL);
#endif
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }
}

static void pah8112es_start_algo(SensorTag tag)
{
    switch (tag) {
        case TAG_HEART:
#ifdef USE_HR_ALGO
            pah8series_ppg_HRD_start();
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            pah8series_ppg_SPO2_start();
#endif
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            pah8series_ppg_RRI_start();
#endif
            break;
        case TAG_OFFBODY:
            pah8series_touch_mode_start();
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            body_info_t body_info;
            sensor_get_body_info(&body_info);
            hrv_stress_init(NULL, NULL, body_info.sex, body_info.age);

            pah8series_ppg_RRI_start();
#elif (defined USE_SDNN_ALGO)
            pah8series_ppg_STRESS_start();
#endif
            break;
        case TAG_BP:
#ifdef USE_VP_ALGO
            //can input calibrate parameter.
            pah8series_ppg_dri_VP_WithoutCal_Estimation_start();
#endif
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }
}

static int pah8112es_init_sensor(SensorTag tag)
{
    int ret = -1;

    switch (tag) {
        case TAG_HEART:
        case TAG_OFFBODY:
#ifdef USE_HR_ALGO
            ret = pah8series_ppg_dri_HRD_init();
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            ret = pah8series_ppg_dri_SPO2_init();
#endif
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            ret = pah8series_ppg_dri_RRI_init();
#endif
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            ret = pah8series_ppg_dri_RRI_init();
#elif (defined USE_SDNN_ALGO)
            ret = pah8series_ppg_dri_STRESS_init();
#endif
            break;
        case TAG_BP:
#ifdef USE_VP_ALGO
            ret = pah8series_ppg_dri_VP_init();
#endif
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }

    return ret;
}

int pah8112es_start_touch_detect(void)
{
    if (hr_sensor_power_flag) {
        return 0;
    }

    pah8series_touch_mode_start();

    return IOT_ERR_SUCCESS;
}

int pah8112_i2c_write(uint8_t addr, uint8_t *data, size_t size)
{
    int ret;

    ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, I2C_SLAVE_ID, addr, data, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);

        sensor_i2c_recovery(TAG_HEART);

        ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, I2C_SLAVE_ID, addr, data, size);
        if (ret != IOT_ERR_SUCCESS) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error again!", __func__);
        }
    }

    return ret;
}

int pah8112_i2c_read(uint8_t addr, uint8_t *data, size_t size)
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

static int pah8112es_convert_raw_data(SensorDevice *dev, hr_sensor_raw_data_t *raw_data)
{
    int ret = IOT_ERR_S_FAILURE;

    if (hr_sensor_power_flag) {
        pah_ppg_data_t *data = (pah_ppg_data_t *)(dev->data_buf);
        raw_data->buf = data->buf;
        raw_data->count = data->ch_num * data->fifo_data_num_per_ch;
        raw_data->ch_num = data->ch_num;
        ret = IOT_ERR_S_SUCCESS;
    }

    return ret;
}

static int32_t pah8112es_get_ppg_data(SensorDevice *dev)
{
    if (hr_sensor_power_flag) {
        has_interrupt_pah = true;

        switch (dev->tag) {
            case TAG_HEART:
#ifdef USE_HR_ALGO
                pah8series_ppg_dri_HRD_task(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
#endif
                break;
            case TAG_SPO2:
#ifdef USE_SPO2_ALGO
                pah8series_read_task_spo2_dri(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
#endif
                break;
            case TAG_RRI:
#ifdef USE_RRI_ALGO
                pah8series_ppg_dri_RRI_task(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
#endif
                break;
            case TAG_OFFBODY:
                pah8series_touch_mode_dri_task(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
                break;
            case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
                pah8series_ppg_dri_RRI_task(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
#elif (defined USE_SDNN_ALGO)
                pah8series_ppg_dri_STRESS_task(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
#endif
                break;
            case TAG_BP:
#ifdef USE_VP_ALGO
                pah8series_ppg_dri_VP_task(&has_interrupt_pah, &has_interrupt_button, &dev->new_timestamp, &ppg_data);
#endif
                break;
            default:
                break;
        }

        dev->data_buf = &ppg_data;

        update_wear_status_to_ap(dev, false);

#ifdef DEBUG_PPG_DATA
        if (hr_sensor_power_flag & (1 << dev->tag)) {
            fill_debug_data(dev, (void *)&ppg_data, NULL, 0, last_timestamp);
        }
        last_timestamp = dev->new_timestamp;
#endif

        return 0;
    }

    return -1;
}

//static int pah8112es_raw_data_input_algo(SensorTag tag, void *buf, uint32_t size)
static bool pah8112es_raw_data_input_algo(SensorDevice *dev)
{
    bool ret = true;

    pah_ppg_data_t *data = (pah_ppg_data_t *)(dev->data_buf);

    switch (dev->tag) {
        case TAG_HEART:
#ifdef USE_HR_ALGO
            ret = hrd_alg_task(data);
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            spo2_alg_task(data);
            ret = spo2_algorithm_calculate_run();
#endif
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            ret = rri_alg_task(data);
#endif
            break;
        case TAG_OFFBODY:
            set_touch_result(data->is_touched);
            break;
        case TAG_PRESSURE:
#if (defined USE_HRV_SERVICE_ALGO && defined USE_RRI_ALGO)
            ret = rri_alg_task(data);
            uint16_t rri_result = (hr_sensor_result[1] << 8) + hr_sensor_result[0];
            hr_sensor_result[0] = 0;
            hr_sensor_result[1] = 0;

            if (rri_result > 0) {
                StressAssess hrv_stress_result = { 0 };
                stress_sensor_data_t stress_data;
                stress_data.acc = 0;
                stress_data.rri = (float)rri_result;
                stress_data.timestamp = sensor_get_ms();

                HRV_Data_In(stress_data, &hrv_stress_result);
                if (hrv_stress_result.StressIndex > 0) {
                    set_hrv_stress_result(hrv_stress_result.StressIndex);
                    set_arr_result(hrv_stress_result.ARR);
                }
            }
#elif (defined USE_SDNN_ALGO)
            //grade = 100, fake.
            stress_alg_task(100, data);
#endif
            break;
        case TAG_BP:
#ifdef USE_VP_ALGO
            vp_alg_task(data);
#endif
            break;
        default:
            break;
    }

    return ret;
}

static int32_t pah8112esInit(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (pah8112es_init_flag == 0) {
        sensor_set_gpio_direction(dev->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(dev->info->hardware_info->gpio_irq_1, dev->info->hardware_info->int_polarity, (Sensor_Int_Handler)hr_sensor_irq_handler);
        pah8112es_init_flag = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t pah8112esClose(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (pah8112es_last_device != dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    pah8112es_last_device = TAG_UNKNOW;
    hr_sensor_power_flag &= ~(1 << dev->tag);

    pah8112es_stop_algo(dev->tag);
    pah_free_ppg_data(&ppg_data);

#ifdef DEBUG_PPG_DATA
    finish_debug_data(dev);
#endif

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : close sensor [%d] sport status [%d] need rri [%d]!", __func__, dev->tag, sensor_get_sport_status(), get_sleep_need_rri());

    if (sensor_get_sport_status() && dev->tag != TAG_HEART) {
        return pah8112esOpen(get_sensor_device(TAG_HEART));
    }

    if (hr_sensor_power_flag == 0 && get_sleep_need_rri() && dev->tag != TAG_RRI) {
        return pah8112esOpen(get_sensor_device(TAG_RRI));
    }

    if (hr_sensor_power_flag == 0 && pah8112es_enable_touch_flag == 1 && !get_sleep_need_rri()) {
        return pah8112esOpen(get_sensor_device(TAG_OFFBODY));
    }

    return IOT_ERR_SUCCESS;
}

static int32_t pah8112esOpen(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : open sensor [%d] last device [%d] power [%d]!", __func__, dev->tag, pah8112es_last_device, hr_sensor_power_flag);

    //最后一位表示佩戴状态，中断模式下佩戴状态保存在全局变量，只有触发中断时才更新该值。不clear这一状态位。
    reset_hr_sensor_result();
    //avoid no call close() when app exit.
    if (hr_sensor_power_flag && pah8112es_last_device != dev->tag && pah8112es_last_device != TAG_UNKNOW) {
        hr_sensor_power_flag |= (1 << dev->tag);
        pah8112es_enable_touch_flag = 0;
        pah8112esClose(get_sensor_device(pah8112es_last_device));
    }

    if (pah8112es_last_device == dev->tag) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] already open!", __func__, dev->tag);
        return IOT_ERR_SUCCESS;
    }

    if (pah8112es_last_device != TAG_UNKNOW && pah8112es_last_device != TAG_OFFBODY) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] open fail! sensor [%d] is open!", __func__, dev->tag, pah8112es_last_device);
        goto error;
    }

    if (hr_sensor_power_flag && pah8112es_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    ret = pah8112es_init_sensor(dev->tag);
    if (ret) {
        goto error;
    }

    hr_sensor_power_flag |= (1 << dev->tag);
    pah8112es_last_device = dev->tag;

    set_cur_heart_rate_sensor(dev->tag);

    pah8112es_start_algo(dev->tag);

    last_timestamp = sensor_get_ms();

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t pah8112esControl(SensorDevice *dev, int cmd, void *arg)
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
        case SENSOR_CTRL_SET_ODR:

            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_POWER:
            if (*param) {
                if (dev->tag == TAG_OFFBODY) {
                    pah8112es_start_touch_flag = 1;
                    pah8112es_enable_touch_flag = 1;
                }

                ret = pah8112esOpen(dev);
            }
            else {
                if (dev->tag == TAG_OFFBODY) {
                    pah8112es_start_touch_flag = 0;
                    pah8112es_enable_touch_flag = 0;
                }
                else if (pah8112es_start_touch_flag == 1) {
                    pah8112es_enable_touch_flag = 1;
                }

                ret = pah8112esClose(dev);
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
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            heartrate_algo_result_register(arg);
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            pah8112es_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            pah8112es_algo_stop(*(SensorType *)arg);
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
        case SENSOR_CTRL_GET_RAW_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            raw_data = (hr_sensor_raw_data_t *)arg;
            ret = pah8112es_convert_raw_data(dev, raw_data);
            break;
        default:
            break;
    }

    return ret;

}

void pah8112es_algo_process(SensorType type, SensorDevice *dev)
{
    if (dev != NULL) {
        if (hr_sensor_power_flag & (1 << dev->tag)) {
            bool ret = pah8112es_raw_data_input_algo(dev);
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

void pah8112es_algo_stop(SensorType type)
{
    (void)type;
}

static const SensorOps pah8112es_ops = {
    .init = pah8112esInit,
    .io_read_data = pah8112es_get_ppg_data,
    .control = pah8112esControl,
};

static const SensorHardWareInfo pah8112es_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = I2C_SLAVE_ID,
    .pin_conf_index = 1,
    .gpio_irq_1 = HR_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 0,
    .chip_id = 0x11,
};

static SensorInfo pah8112es_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_FIFO_MODE,
    .hardware_info = &pah8112es_hw_info,
    .sensor_support_info = 0x4FF,    //bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode.
    .sensor_model = HR_SENSOR_PAH8112,
};

SensorDevice pah8112es_hr = {
    .ops = &pah8112es_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "pah8112es",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8112es_info,
};

SensorDevice pah8112es_spo2 = {
    .ops = &pah8112es_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_SPO2,
    .name = "pah8112es",
    .irq_cb_flag = SENSOR_HR_SENSOR_SPO2_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8112es_info,
};

SensorDevice pah8112es_rri = {
    .ops = &pah8112es_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_RRI,
    .name = "pah8112es",
    .irq_cb_flag = SENSOR_HR_SENSOR_RRI_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8112es_info,
};

SensorDevice pah8112es_offbody = {
    .ops = &pah8112es_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "pah8112es",
    .irq_cb_flag = SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8112es_info,
};

SensorDevice pah8112es_bp = {
    .ops = &pah8112es_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_BP,
    .name = "pah8112es",
    .irq_cb_flag = SENSOR_HR_SENSOR_BP_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8112es_info,
};

SensorDevice pah8112es_press = {
    .ops = &pah8112es_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_PRESSURE,
    .name = "pah8112es",
    .irq_cb_flag = SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &pah8112es_info,
};
#endif
