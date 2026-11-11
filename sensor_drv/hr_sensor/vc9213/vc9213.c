#include "vc921x_core_com.h"
#include "vc921x_user_app.h"
#include "vc921x_sample_result.h"
#include "vc921x_driver_com.h"
#include "algo.h"

#include "sensor_heartrate_api.h"
#include "hr_sensor_list.h"
#include "sensor_heartrate_api.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_common_interface.h"
#include "sensorhub_i2c_config.h"

#ifdef USE_HR_SENSOR_VC9213

#ifdef GSENSER_DATA
#define ACC_MAX_NUM    60
static int16_t acc_data[3 * ACC_MAX_NUM];  /* For MEMS Buffer space define */
static uint8_t acc_num = ACC_MAX_NUM;
#endif

static uint8_t vc9213_init_flag;
static SensorTag vc9213_last_device;
static uint8_t vc9213_start_touch_flag;
static uint8_t vc9213_enable_touch_flag;
static sensor_timer_t vc9213_stress_timer;
static vcare_ppg_device_t *vcare_ppg_device;
static Vc921xAlgoDataTypeDef vc9213_data;
static SensorTag vc9213_working_device;
static int32_t ppg_buffer[VC921x_PPGSLOT_BUFFER_NUM * 3];

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;
static int32_t vc9213Open(SensorDevice *dev);

SensorTag get_working_device(void)
{
    return vc9213_working_device;
}

static int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static uint32_t _vc9213_convert_raw_data(vcare_ppg_device_t *pdev, unsigned char hr_slot)
{
    vc921x_sample_info_t *result_info = NULL;
    vc921x_sample_slot_t *result = NULL;
    unsigned char adc_param = 0;
    int i = 0;
    result_info = (vc921x_sample_info_t *)pdev->result;
    result = &result_info->slot_result[hr_slot]; /* 驱动中初始化slot0为心率绿光ppg */
    adc_param = (result_info->adc_resolution - 16) / 2;
    for (i = 0; i < result->ppg_num; i++) {
        ppg_buffer[i] = (adc_param << 24) | VC921x_GET_SLOT_SAMPLE_DATA(result_info, hr_slot, i); /* 驱动中初始化slot0为心率绿光ppg */
    }

    return (uint32_t)result->ppg_num;
}

static int vc9213_convert_raw_data(SensorDevice *dev, hr_sensor_raw_data_t *raw_data)
{
    int ret = IOT_ERR_S_FAILURE;

    if (hr_sensor_power_flag && vcare_ppg_device) {
        Vc921xAlgoDataTypeDef *data = (Vc921xAlgoDataTypeDef *)dev->data_buf;
        raw_data->count = _vc9213_convert_raw_data((vcare_ppg_device_t *)data->ppg_data, 0);
        raw_data->buf = (char *)ppg_buffer;
        raw_data->ch_num = 1;
        ret = IOT_ERR_S_SUCCESS;
    }

    return ret;
}

static int32_t vc9213_get_raw_data(SensorDevice *dev)
{
    if (hr_sensor_power_flag && vcare_ppg_device) {
        unsigned char heart_algo_mode = 0, spo2_algo_mode = 0;
        if (dev->tag == TAG_HEART && sensor_get_sport_status()) {
            heart_algo_mode = 1;
        }
        else if (dev->tag == TAG_SPO2) {
            spo2_algo_mode = 1;
        }

        vc921x_usr_get_sample_data(&vc9213_data, heart_algo_mode, spo2_algo_mode);
        dev->data_buf = (void *)&vc9213_data;

        update_wear_status_to_ap(dev, false);

        return 0;
    }

    return -1;
}

static void vc9213_algo_process(SensorType type, SensorDevice *dev)
{
    if (hr_sensor_power_flag & (1 << dev->tag)) {
        vc921x_usr_process_device_handler((Vc921xAlgoDataTypeDef *)dev->data_buf);
        if (heartrate_algo_result_cb != NULL) {
            if (dev->tag == TAG_OFFBODY) {
                update_wear_status_to_ap(dev, true);
            }
            else if (is_valid_hr_result()) {
                heartrate_algo_result_cb(type, (void *)get_hr_sensor_result());
            }
            reset_hr_sensor_result();
        }
    }

    memset(&vc9213_data, 0, sizeof(vc9213_data));
}

static void vc9213_algo_stop(SensorType type)
{
    return;
}

static int32_t vc9213Close(SensorDevice *dev)
{
    if (!dev || !vcare_ppg_device) {
        return IOT_ERR_S_FAILURE;
    }

    if (vc9213_last_device != dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    vc9213_last_device = TAG_UNKNOW;
    hr_sensor_power_flag &= ~(1 << dev->tag);

#ifdef GSENSER_DATA
    if (dev->tag != TAG_OFFBODY) {
        set_start_gsensor_data_to_hr_sensor_flag(0);
    }
#endif
#if 0
    vcare_ppg_device->ops->stop_work();
    recover_ppg_odr(dev);

#ifdef DEBUG_PPG_DATA
    finish_debug_data(dev);
#endif

    if (sensor_get_sport_status() && dev->tag != TAG_HEART) {
        set_ppg_odr(get_sensor_device(TAG_HEART), sport_hr_odr);
        return vc9213Open(get_sensor_device(TAG_HEART));
    }

    if (hr_sensor_power_flag == 0 && vc9213_enable_touch_flag == 1) {
        set_ppg_odr(get_sensor_device(TAG_OFFBODY), PPG_SAMPLE_20HZ);
        return vc9213Open(get_sensor_device(TAG_OFFBODY));
    }
#else
    sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, false);
    vcare_ppg_device->ops->stop_work();
    memset(&vc9213_data, 0, sizeof(vc9213_data));

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : close sensor [%d] sport status [%d] need rri [%d]!", __func__, dev->tag, sensor_get_sport_status(), get_sleep_need_rri());

    if (sensor_get_sport_status() && dev->tag != TAG_HEART) {
        return vc9213Open(get_sensor_device(TAG_HEART));
    }

    if (hr_sensor_power_flag == 0 && get_sleep_need_rri() && dev->tag != TAG_RRI) {
        return vc9213Open(get_sensor_device(TAG_RRI));
    }

    if (hr_sensor_power_flag == 0 && vc9213_enable_touch_flag == 1 && !get_sleep_need_rri()) {
        return vc9213Open(get_sensor_device(TAG_OFFBODY));
    }
#endif
    return IOT_ERR_SUCCESS;
}

static int32_t vc9213Open(SensorDevice *dev)
{
    int ret = 0;

    if (!dev || !vcare_ppg_device) {
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : open sensor [%d] last device [%d] power [%d]!", __func__, dev->tag, vc9213_last_device, hr_sensor_power_flag);

    //最后一位表示佩戴状态，中断模式下佩戴状态保存在全局变量，只有触发中断时才更新该值。不clear这一状态位。
    reset_hr_sensor_result();
    /*avoid no call close() when app exit. */
    if (hr_sensor_power_flag && vc9213_last_device != dev->tag && vc9213_last_device != TAG_UNKNOW) {
        hr_sensor_power_flag |= (1 << dev->tag);
        vc9213_enable_touch_flag = 0;
        vc9213Close(get_sensor_device(vc9213_last_device));
    }

    if (vc9213_last_device == dev->tag) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] already open!", __func__, dev->tag);
        return IOT_ERR_SUCCESS;
    }

    if (vc9213_last_device != TAG_UNKNOW && vc9213_last_device != TAG_OFFBODY) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] open fail! sensor [%d] is open!", __func__, dev->tag, vc9213_last_device);
        goto error;
    }

    if (hr_sensor_power_flag && vc9213_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    InitParamTypeDef init_param = {400, WORK_MODE_HR, 0};

    switch (dev->tag) {
        case TAG_HEART:
            init_param.work_mode = WORK_MODE_HR;
            break;
        case TAG_SPO2:
            init_param.work_mode = WORK_MODE_SPO2;
            break;
        case TAG_HRV:
            init_param.work_mode = WORK_MODE_HR;
            break;
        case TAG_PRESSURE:
            init_param.work_mode = WORK_MODE_HR;
            break;
        case TAG_OFFBODY:
            init_param.work_mode = WORK_MODE_WEAR;
            break;
        case TAG_RRI:
            init_param.work_mode = WORK_MODE_HR;
            break;
        case TAG_HR_LEAK:
        case TAG_HR_IR:
        case TAG_HR_BIO:
            init_param.work_mode = WORK_MODE_FACTORY0;
            break;
        default:
            init_param.work_mode = WORK_MODE_UNDEFINED;
            break;
    }

    if (init_param.work_mode == WORK_MODE_UNDEFINED) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] unsupport!", __func__, dev->tag);
        goto error;
    }

    hr_sensor_power_flag |= (1 << dev->tag);
    vc9213_last_device = dev->tag;
    vc9213_working_device = dev->tag;

    set_cur_heart_rate_sensor(dev->tag);

    sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, true);

    vcare_ppg_device->ops->dev_init(&init_param);
//  vcare_ppg_device->ops->start_work();

#ifdef GSENSER_DATA
    if (dev->tag != TAG_OFFBODY) {
        set_start_gsensor_data_to_hr_sensor_flag(1);
    }
#endif
    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

static int32_t vc9213Init(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (vc9213_init_flag == 0) {
        unsigned char pchip_id, pvers_id;
        char *drv_name;

        vcare_ppg_device = get_vc921x_device();
        if (!vcare_ppg_device) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vc9213 get device NULL!");
            return IOT_ERR_S_FAILURE;
        }
        vcare_ppg_device->ops->get_dev_info(&pchip_id, &pvers_id, &drv_name, NULL);
        if (pchip_id != VC9213_CHIP_ID || pvers_id != VC9213_VERS_ID) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vc9213 read chip id error!chip_id:0x%x, vers_id:0x%x", pchip_id, pvers_id);
            vc921x_drv_memroy_free();
            return IOT_ERR_S_FAILURE;
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "vc9213 init ok!");
        }

        sensor_set_gpio_direction(dev->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(dev->info->hardware_info->gpio_irq_1, dev->info->hardware_info->int_polarity, (Sensor_Int_Handler)hr_sensor_irq_handler);

        vc9213_init_flag = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t vc9213Control(SensorDevice *dev, int cmd, void *arg)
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
                    vc9213_start_touch_flag = 1;
                    vc9213_enable_touch_flag = 1;
                }

                ret = vc9213Open(dev);
            }
            else {
                if (dev->tag == TAG_OFFBODY) {
                    vc9213_start_touch_flag = 0;
                    vc9213_enable_touch_flag = 0;
                }
                else if (vc9213_start_touch_flag == 1) {
                    vc9213_enable_touch_flag = 1;
                }

                ret = vc9213Close(dev);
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

            vc9213_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            vc9213_algo_stop(*(SensorType *)arg);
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
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = vc921x_usr_set_calibration_data(arg);
            break;
        case SENSOR_CTRL_GET_RAW_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            raw_data = (hr_sensor_raw_data_t *)arg;
            ret = vc9213_convert_raw_data(dev, raw_data);
            break;
        case SENSOR_CTRL_FINISH_SYNC:
            vc921x_drv_finished_sync(NULL);
            break;
        default:
            break;
    }

    return ret;
}

#ifdef SENSOR_HUB_APP
static void vc9213_stress_handler(void *param)
#else
static void vc9213_stress_handler(uint32_t param)
#endif
{
    (void)param;
//    vc921x_stress_calculate();
}

static const SensorOps vc9213_ops = {
    .init = vc9213Init,
    .io_read_data = vc9213_get_raw_data,
    .control = vc9213Control,
};

static const SensorHardWareInfo vc9213_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = VC9213_SLAVE_ADDR,
    .fifo_max = 0,
    .chip_id = VC9213_CHIP_ID,
    .pin_conf_index = 1,
    .gpio_irq_1 = HR_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
};

static SensorInfo vc9213_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_FIFO_MODE,
    .hardware_info = &vc9213_hw_info,
    .sensor_support_info = 0x4D7,    /*bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode. */
    .sensor_model = HR_SENSOR_VC9213,
};

static SensorInfo vc9213_stress_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_FIFO_INT_AND_POLLING_MODE,
    .hardware_info = &vc9213_hw_info,
    .sensor_support_info = 0x4D7,    /*bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode. */
    .sensor_model = HR_SENSOR_VC9213,
};

SensorDevice vc9213_hr = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
};

SensorDevice vc9213_spo2 = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_SPO2,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_SPO2_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
};
#if 0
SensorDevice vc9213_pressure = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_PRESSURE,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_stress_info,
#ifdef SENSOR_HUB_APP
    .polling_timer = (void *)&vc9213_stress_timer,
#else
    .polling_timer = NULL,
#endif
//    .polling_period = VC9213_STRESS_TIMER_PERIOD,
    .polling_timer_callback = vc9213_stress_handler,
};
#else
SensorDevice vc9213_pressure = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_PRESSURE,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_PRESSURE_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
};
#endif

SensorDevice vc9213_rri = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_RRI,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_RRI_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
};

SensorDevice vc9213_offbody = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
    .polling_timer = NULL,
};

SensorDevice vc9213_leak = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HR_LEAK,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_LEAK_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
    .polling_timer = NULL,
};

SensorDevice vc9213_ir = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HR_IR,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_IR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
    .polling_timer = NULL,
};

SensorDevice vc9213_bio = {
    .ops = &vc9213_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HR_BIO,
    .name = "vc9213",
    .irq_cb_flag = SENSOR_HR_SENSOR_BIO_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &vc9213_info,
    .polling_timer = NULL,
};

#endif
