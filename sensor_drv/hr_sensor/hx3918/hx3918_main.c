#include "sensor_heartrate_api.h"
#include "hr_sensor_list.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_common_interface.h"
#include "sensorhub_i2c_config.h"
#include "sasos/thread_project_config.h"

#ifdef USE_HR_SENSOR_HX3918

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "hx3918.h"
#include "hx3918_main.h"

#ifdef SAR_ALG_LIB
#include "hx3918_prox.h"
#endif

#ifdef HRS_ALG_LIB
#include "hx3918_hrs_agc.h"
#include "hx3918_tyhx_hrs_alg.h"
#endif

#ifdef SPO2_ALG_LIB
#include "hx3918_spo2_agc.h"
#include "hx3918_tyhx_spo2_alg.h"
#endif

#ifdef HRV_ALG_LIB
#include "hx3918_hrv_agc.h"
#include "hx3918_tyhx_hrv_alg.h"
#endif

#ifdef CHECK_TOUCH_LIB
#include "hx3918_check_touch.h"
#endif
#include "hx3918_factory_test.h"

#ifdef TIMMER_MODE
int16_t hx3918_agc_task_id;
static sasos_msg_t hx3918_agc_msg[64];
static char hx3918_agc_task_stack[HX3918_AGC_TASK_STACK_SIZE];

static uint8_t hx3918_algo_result_flag = 0;     //0:no result,  1:have result.

#define OFFWRIST_RETRY_TIMES    3
static uint8_t offwrist_status_for_algo[OFFWRIST_RETRY_TIMES];
static uint32_t offwrist_status_cnt;
#endif

static hx3918_ppg_data_t hx3918_ppg_data;

static uint8_t hx3918_init_flag;
static uint8_t hx3918_enable_touch_flag;
static uint8_t hx3918_start_touch_flag;
static SensorTag hx3918_last_device = TAG_UNKNOW;

static SensorType cur_sensor_type;

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static int32_t hx3918Close(SensorDevice *dev);

static int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static void hx3918_power_on_enable(SensorDevice *dev, uint8_t on)
{
    sensor_set_gpio_val(dev->info->hardware_info->gpio_rst, on);
}

static uint8_t hx3918_light_leak_Check(void)
{
    uint8_t ret = IOT_ERR_SUCCESS;

    if (!hx3918_init(FT_LEAK_LIGHT_MODE)) {
        ret = IOT_ERR_S_FAILURE;
    }

    return ret;
}

static uint8_t hx3918_ft_gray_card_test(void)
{
    uint8_t ret = IOT_ERR_SUCCESS;

    if (!hx3918_init(FT_GRAY_CARD_MODE)) {
        ret = IOT_ERR_S_FAILURE;
    }

    return ret;
}

static uint8_t hx3918_lab_test(void)
{
    uint8_t ret = IOT_ERR_SUCCESS;

    if (!hx3918_init(LAB_TEST_MODE)) {
        ret = IOT_ERR_S_FAILURE;
    }

    return ret;
}

static uint32_t hx3918_wear_check_state(void)
{
    uint8_t wear_check = 1;
#ifdef TIMMER_MODE
    int i;

    if (hr_sensor_power_flag == 0) {
        wear_check = (uint8_t)hx3918_wear_check_touch();
#ifdef USE_HR_ALGO
        hx3918_hrs_disable();
#endif
#ifdef USE_SPO2_ALGO
        hx3918_spo2_disable();
#endif
    }
    else {
        if (hx3918_algo_result_flag) {
            for (i = 0; i < OFFWRIST_RETRY_TIMES; i++) {
                if (offwrist_status_for_algo[i] == 1) {
                    break;
                }
            }

            if (i == OFFWRIST_RETRY_TIMES) {
                wear_check = 0;
            }
            else {
                wear_check = 1;
            }

        }
        else {
            wear_check = 1;    //unable judge wear status.
        }
    }
#endif
    return (uint32_t)wear_check;
}

//irq:667ms, hr:318ms, algo:几毫秒到十几毫秒.
static int32_t hx3918_get_raw_data(SensorDevice *dev)
{
    if (hr_sensor_power_flag & (1 << dev->tag) == 0) {
        return -1;
    }

    #if defined(INT_MODE)
    hx3918_agc_Int_handle();
    #endif
    #ifdef SAR_ALG_LIB
    if (get_hr_sar_switch()) {
        hx3918_report_prox_status();
    }
    #endif

    switch (dev->tag) {
        case TAG_HEART:
#ifdef USE_HR_ALGO
            hx3918_hrs_ppg_read_data((void *)&hx3918_ppg_data);
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            hx3918_spo2_ppg_read_data((void *)&hx3918_ppg_data);
#endif
            break;
        case TAG_HRV:
        case TAG_PRESSURE:
#if (defined USE_SDNN_ALGO) || (defined USE_HRV_ALGO)
            hx3918_hrs_ppg_read_data((void *)&hx3918_ppg_data);
#endif
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            hx3918_rri_ppg_read_data((void *)&hx3918_ppg_data);
#endif
            break;
        case TAG_OFFBODY:
            hx3918_wear_ppg_Int_handle();
            break;
        default:
            break;
    }

    dev->data_buf = (void *)&hx3918_ppg_data;
    return 0;
}

static int32_t hx3918Open(SensorDevice *dev)
{
    bool ret = false;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    reset_hr_sensor_result();

    //avoid no call close() when app exit.
    if (hr_sensor_power_flag && hx3918_last_device != dev->tag && hx3918_last_device != TAG_UNKNOW) {
        hr_sensor_power_flag |= (1 << dev->tag);
        hx3918_enable_touch_flag = 0;
        hx3918Close(get_sensor_device(hx3918_last_device));
    }

    if (hx3918_last_device == dev->tag) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] already open!", __func__, dev->tag);
        return IOT_ERR_SUCCESS;
    }

    if (hx3918_last_device != TAG_UNKNOW && hx3918_last_device != TAG_OFFBODY) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] open fail! sensor [%d] is open!", __func__, dev->tag, hx3918_last_device);
        goto error;
    }

    if (hr_sensor_power_flag && hx3918_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    hx3918_power_on_enable(dev, 1);

    switch (dev->tag) {
        case TAG_HEART:
#ifdef USE_HR_ALGO
            ret = hx3918_init(HRS_MODE);
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            ret = hx3918_init(SPO2_MODE);
#endif
            break;
        case TAG_HRV:
        case TAG_PRESSURE:
#if (defined USE_SDNN_ALGO) || (defined USE_HRV_ALGO)
            ret = hx3918_init(HRS_MODE);
#endif
            break;
        case TAG_OFFBODY:
            ret = hx3918_init(WEAR_MODE);
//            ret = hx3918_init(LIVING_MODE);
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            ret = hx3918_init(RRI_MODE);
#endif
            break;
        case TAG_HR_CALIBRATE:
            ret = true;
            break;
        default:
            break;
    }

    if (!ret) {
        goto error;
    }

    hr_sensor_power_flag |= (1 << dev->tag);
    hx3918_last_device = dev->tag;

    set_cur_heart_rate_sensor(dev->tag);
#ifdef TIMMER_MODE
    memset(offwrist_status_for_algo, 0, sizeof(offwrist_status_for_algo));
    offwrist_status_cnt = 0;
#endif
    return IOT_ERR_SUCCESS;
error:
    //open fail, no need close.
    hx3918_power_on_enable(dev, 0);
    return IOT_ERR_S_FAILURE;
}

static int32_t hx3918Close(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    hx3918_last_device = TAG_UNKNOW;
    hr_sensor_power_flag &= ~(1 <<dev->tag);

    switch (dev->tag) {
        case TAG_HEART:
#ifdef USE_HR_ALGO
            hx3918_hrs_disable();
#endif
            break;
        case TAG_SPO2:
#ifdef USE_SPO2_ALGO
            hx3918_spo2_disable();
#endif
            break;
        case TAG_HRV:
        case TAG_PRESSURE:
#if (defined USE_SDNN_ALGO) || (defined USE_HRV_ALGO)
            hx3918_hrs_disable();
#endif
            break;
        case TAG_OFFBODY:
#ifdef USE_HR_ALGO
            hx3918_hrs_disable();
#endif
#ifdef USE_SPO2_ALGO
            hx3918_spo2_disable();
#endif
            break;
        case TAG_RRI:
#ifdef USE_RRI_ALGO
            hx3918_hrs_disable();
#endif
            break;
        case TAG_HR_CALIBRATE:
            break;
        default:
            break;
    }
#ifdef TIMMER_MODE
    hx3918_algo_result_flag = 0;
#endif
    if (sensor_get_sport_status() && dev->tag != TAG_HEART) {
        return hx3918Open(get_sensor_device(TAG_HEART));
    }

    if (hr_sensor_power_flag == 0 && hx3918_enable_touch_flag == 1) {
        return hx3918Open(get_sensor_device(TAG_OFFBODY));
    }

    hx3918_power_on_enable(dev, 0);

    return IOT_ERR_SUCCESS;
}

static void hx3918_algo_process(SensorType type, SensorDevice *dev)
{
    hx3918_ppg_data_t *data = (hx3918_ppg_data_t *)(dev->data_buf);

    if (hr_sensor_power_flag & (1 << dev->tag)) {
        cur_sensor_type = type;
        switch (dev->tag) {
            case TAG_HEART:
#ifdef USE_HR_ALGO
                hx3918_hrs_ppg_glao_process((void *)data);
#endif
                break;
            case TAG_SPO2:
#ifdef USE_SPO2_ALGO
                hx3918_spo2_ppg_glao_process((void *)data);
#endif
                break;
            case TAG_HRV:
            case TAG_PRESSURE:
#if (defined USE_SDNN_ALGO) || (defined USE_HRV_ALGO)
                hx3918_hrs_ppg_glao_process((void *)data);
#endif
                break;
             case TAG_RRI:
#ifdef USE_RRI_ALGO
                hx3918_rri_ppg_glao_process((void *)data);
#endif
                break;
        case TAG_OFFBODY:
                break;
            default:
                break;
        }

#ifdef TIMMER_MODE
        hx3918_algo_result_flag = 1;
        offwrist_status_for_algo[offwrist_status_cnt % OFFWRIST_RETRY_TIMES] = hr_sensor_result[4];
        offwrist_status_cnt++;
#endif
        if (heartrate_algo_result_cb != NULL) {
            if (dev->tag == TAG_OFFBODY || is_valid_hr_result()) {
                heartrate_algo_result_cb(type, (void *)get_hr_sensor_result());
                reset_hr_sensor_result();
            }
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hr:%d, spo2:%d, dbp:%d, sbp:%d, touch:%d.", hr_sensor_result[0], hr_sensor_result[1], hr_sensor_result[2], hr_sensor_result[3], hr_sensor_result[4]);
}

static void hx3918_algo_stop(SensorType type)
{
    (void)type;
    return;
}

#ifdef TIMMER_MODE
void *hx3918_agc_task_handle(void *arg)
{
    sensorhub_msg_t msg;
    sasos_msg_init_queue(hx3918_agc_msg, 64);

    while (1) {
        sasos_msg_receive((sasos_msg_t *)&msg);
        uint32_t cmd = msg.type;
        switch (cmd) {
            case MSG_AGC_TIMER_HANDLE:
                agc_timeout_handler(NULL);
                break;
            default:
                break;
        }
    }
}
#endif
static int32_t hx3918Init(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    int ret = IOT_ERR_SUCCESS;

    if (hx3918_init_flag == 0) {
#ifdef TIMMER_MODE
        if (hx3918_agc_task_id == 0) {
            hx3918_agc_task_id = sasos_thread_create(hx3918_agc_task_stack, HX3918_AGC_TASK_STACK_SIZE, HX3918_AGC_TASK_PRIORITY, THREAD_CREATE_STACKTEST, hx3918_agc_task_handle, NULL, "hx3918_agc_task");
        }
#endif
        sensor_set_gpio_direction(dev->info->hardware_info->gpio_rst, 1);//output
        hx3918_power_on_enable(dev, 1);
        hx3918_delay(5);

        if (!hx3918_chip_check()) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, check chip id fail!", __func__);
            ret = IOT_ERR_S_FAILURE;
            goto exit;
        }

#ifdef SAR_ALG_LIB
        if (!hx3918_prox_init()) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, prox init fail!", __func__);
            ret = IOT_ERR_S_FAILURE;
            goto exit;
        }
#endif

        sensor_set_gpio_direction(dev->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(dev->info->hardware_info->gpio_irq_1, dev->info->hardware_info->int_polarity, (Sensor_Int_Handler)hr_sensor_irq_handler);

        hx3918_init_flag = 1;
exit:
        hx3918_power_on_enable(dev, 0);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, %s!", __func__, ret ? "init fail" : "init success");

    return ret;
}

static int32_t hx3918Control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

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
                    hx3918_start_touch_flag = 1;
                    hx3918_enable_touch_flag = 1;
                }

                ret = hx3918Open(dev);
            }
            else {
                if (dev->tag == TAG_OFFBODY) {
                    hx3918_start_touch_flag = 0;
                    hx3918_enable_touch_flag = 0;
                }
                else if (hx3918_start_touch_flag == 1) {
                    hx3918_enable_touch_flag = 1;
                }

                ret = hx3918Close(dev);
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

            hx3918_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            hx3918_algo_stop(*(SensorType *)arg);
            break;
        case SENSOR_CTRL_WEAR_CHECK:
            *param = hx3918_wear_check_state();
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
#ifdef SAR_ALG_LIB
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            if (!hx3918_exec_calibration(arg)) {
                ret = IOT_ERR_S_FAILURE;
            }
#endif
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
#ifdef SAR_ALG_LIB
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            if (!hx3918_set_calibration_data(arg)) {
                ret = IOT_ERR_S_FAILURE;
            }
#endif
            break;
        //case SENSOR_CTRL_EXEC_CALIBRATION:
//            ret = (hx3918_prox_factory_hanging_cali() == true ? 0:-1);
        //break;
        case SENSOR_CTRL_LIGHT_LEAK_CHECK:
            ret = hx3918_light_leak_Check();
            break;
        case SENSOR_CTRL_FT_GRAY_CARD_MODE:
            ret = hx3918_ft_gray_card_test();
            break;
        case SENSOR_CTRL_LAB_TEST_MODE:
            ret = hx3918_lab_test();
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
        default:
            break;
    }

    return ret;
}

static const SensorOps hx3918_ops = {
    .init = hx3918Init,
    .io_read_data = hx3918_get_raw_data,
    .control = hx3918Control,
};

static const SensorHardWareInfo hx3918_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = HX3918_SLAVE_ADDR,
    .pin_conf_index = 1,
    .gpio_irq_1 = HR_SENSOR_GPIO_INT1,
    .pull_mode = StrongPullUp,
    .gpio_rst = HR_SENSOR_GPIO_EN,
    .fifo_max = 0,
    .chip_id = HX3918_CHIP_ID,
};

static SensorInfo hx3918_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_FIFO_MODE,
    .sensor_support_info = 0x4F1,    //bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode.
    .hardware_info = &hx3918_hw_info,
    .sensor_model = HR_SENSOR_HX3918,
};

SensorDevice hx3918_hr = {
    .ops = &hx3918_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "hx3918",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &hx3918_info,
    .polling_timer = NULL,
};

SensorDevice hx3918_spo2 = {
    .ops = &hx3918_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_SPO2,
    .name = "hx3918",
    .irq_cb_flag = SENSOR_HR_SENSOR_SPO2_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &hx3918_info,
    .polling_timer = NULL,
};

SensorDevice hx3918_hrv = {
    .ops = &hx3918_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HRV,
    .name = "hx3918",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRV_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &hx3918_info,
    .polling_timer = NULL,
};

SensorDevice hx3918_pressure = {
    .ops = &hx3918_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_PRESSURE,
    .name = "hx3918",
    .irq_cb_flag = SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &hx3918_info,
    .polling_timer = NULL,
};

SensorDevice hx3918_offbody = {
    .ops = &hx3918_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "hx3918",
    .irq_cb_flag = SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &hx3918_info,
    .polling_timer = NULL,
};

SensorDevice hx3918_cali = {
    .ops = &hx3918_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HR_CALIBRATE,
    .name = "hx3918",
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &hx3918_info,
};

#endif
