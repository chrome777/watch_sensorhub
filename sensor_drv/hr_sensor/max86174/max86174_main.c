/* Platform support */

/* C library */
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "sensor_heartrate_api.h"
#include "hr_sensor_list.h"
#include "sensor_heartrate_api.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_common_interface.h"
#include "sensorhub_i2c_config.h"

#include "max86174_main.h"
#include "vitasync_drv_heart.h"

static uint8_t max86174_init_flag;
static uint8_t max86174_enable_touch_flag;
static uint8_t max86174_start_touch_flag;

volatile bool has_interrupt_button;
volatile bool has_interrupt_pah;

static SensorTag max86174_last_device;

static uint8_t ppg_work_status;
static uint8_t got_time_out;

static uint32_t max86174_data_seq;
static uint8_t readBuf[round_up(VITASYNC_SENSOR_SAMPLES*NUM_BYTES_PER_SAMPLE, __DMA_ALIGNED_LINE_SIZE)] __attribute__ ((aligned(32)));    // array to store register reads
static float adcCountArr[VITASYNC_SENSOR_SAMPLES][VITASYNC_SENSOR_CH];                    // array to store ADC counts
static float imuCountArr[VITASYNC_SENSOR_SAMPLES][VITASYNC_SENSOR_CH];                    // array to store IMU counts
//static int8_t out_ch[NUM_SAMPLES_PER_INT];
static vitasync_heart_config_led_t measx_cfg = {1, 1, 1, 0, 0, 0};

static int16_t acc_data[3 * ACC_MAX_NUM];  /* For MEMS Buffer space define */
static uint8_t acc_num = ACC_MAX_NUM;

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static vitasync_algo_feed_ppg_f32_func vitasync_algo_feed_ppg_func_cb;
static vitasync_algo_feed_imu_f32_func vitasync_algo_feed_imu_func_cb;

void vitasync_algo_feed_ppg_f32_register(vitasync_algo_feed_ppg_f32_func cb)
{
    vitasync_algo_feed_ppg_func_cb = cb;
}

void vitasync_algo_feed_imu_f32_register(vitasync_algo_feed_imu_f32_func cb)
{
    vitasync_algo_feed_imu_func_cb = cb;
}

static int32_t max86174Open(SensorDevice *dev);
static int32_t max86174Close(SensorDevice *dev);

static int max86174_is_irq_mode(SensorDevice *dev)
{
    int ret = 0;

    if (dev->tag == TAG_OFFBODY || dev->tag == TAG_HEART || dev->tag == TAG_SPO2) {
        ret = 1;
    }

    return ret;
}

static int max86174_need_gsensor_data(SensorDevice *dev)
{
    int ret = 0;

    switch (dev->tag) {
        case TAG_HEART:
        case TAG_SPO2:
            ret = 0;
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

static void max86174_stop_algo(SensorTag tag)
{
    switch (tag) {
        case TAG_OFFBODY:
            break;
        case TAG_HEART:
            vitasync_drv_heart_close();
            break;
        case TAG_SPO2:
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }
}

static void max86174_start_algo(SensorTag tag)
{
    switch (tag) {
        case TAG_OFFBODY:
            break;
        case TAG_HEART:
            vitasync_heart_init_from_datasheet(&measx_cfg);
            break;
        case TAG_SPO2:
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : unknown func type!", __func__);
            break;
    }
}

static int max86174_init_sensor(SensorTag tag)
{
    return 0;
}

int max86174_i2c_write(uint8_t slave_addr, uint8_t addr, const uint8_t *data, size_t size)
{
    int ret;

    ret = sensor_i2c_write(HR_SENSOR_I2C_INDEX, slave_addr, addr, (uint8_t *)data, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);
    }

    return ret;
}

int max86174_i2c_read(uint8_t slave_addr, uint8_t addr, uint8_t *data, size_t size)
{
    int ret;

    ret = sensor_i2c_read(HR_SENSOR_I2C_INDEX, slave_addr, addr, data, size);
    if (ret != IOT_ERR_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : error!", __func__);
    }

    return ret;
}

static int32_t max86174_get_ppg_data(SensorDevice *dev)
{
    int ret = -1;
    int ix;
    int8_t out_ch;
    int ch_cnt[VITASYNC_SENSOR_CH] = { 0 };
    int32_t adc_count, imu_count;

    if (hr_sensor_power_flag) {
        imu_count = vitasync_heart_gsensor_read(imuCountArr);
        if (imu_count) {
//            for (ix = 0; ix < imu_count; ix++) {
//                printf("kx122[%d]:[%d, %d, %d].\n", ix, (int)imuCountArr[ix][0], (int)imuCountArr[ix][1], (int)imuCountArr[ix][2]);
//            }
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : read gsensor error!", __func__);
        }

        uint16_t count = vitasync_heart_get_fifo_count();
        if (count > 0) {
            vitasync_heart_read_data(readBuf, count * NUM_BYTES_PER_SAMPLE);
            for (ix = 0; ix < count * NUM_BYTES_PER_SAMPLE; ix += NUM_BYTES_PER_SAMPLE)    {    // parse the FIFO data
                vitasync_heart_parse_sample(&readBuf[ix], &out_ch, &adc_count);
                if (out_ch >= 0 && out_ch < VITASYNC_SENSOR_CH) {
                    adcCountArr[ch_cnt[out_ch]++][out_ch] = convert_20bit_adc_value(adc_count);
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s]:[out_ch:%d, adc_count:%d,adcCountArr[%d][%d]:%f].\n", __func__, out_ch, adc_count, ch_cnt[out_ch] - 1, out_ch, adcCountArr[ch_cnt[out_ch] - 1][out_ch]);
                }
                else {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : heart parse sample error!", __func__);
                }
            }
//            dev->data_buf = (void *)adcCountArr;
            ret = 0;
        }
    }

    return ret;
}

static bool max86174_raw_data_input_algo(SensorDevice *dev)
{
    bool ret = true;

    switch (dev->tag) {
        case TAG_OFFBODY:
            break;
        case TAG_HEART:
            if (vitasync_algo_feed_imu_func_cb) {
                vitasync_algo_feed_imu_func_cb(imuCountArr, max86174_data_seq);
            }

            if (vitasync_algo_feed_ppg_func_cb) {
                vitasync_algo_feed_ppg_func_cb(adcCountArr, vitasync_heart_led_level_get().green_led_strength, max86174_data_seq);
            }
            max86174_data_seq++;
            break;
        case TAG_SPO2:
            break;
        default:
            break;
    }

    memset(adcCountArr, 0, sizeof(adcCountArr));

    return ret;
}

static int32_t max86174Init(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (max86174_init_flag == 0) {
        if (vitasync_check_chip_id()) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : max86174 sensor [%d] read chip id fail!", __func__, dev->tag);
            return IOT_ERR_S_FAILURE;
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "[%s] : max86174 sensor [%d] read chip id success!", __func__, dev->tag);
        }
        sensor_set_gpio_direction(dev->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(dev->info->hardware_info->gpio_irq_1, dev->info->hardware_info->int_polarity, (Sensor_Int_Handler)hr_sensor_irq_handler);

        max86174_init_flag = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t max86174Close(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (max86174_last_device != dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    max86174_last_device = TAG_UNKNOW;
    hr_sensor_power_flag &= ~(1 << dev->tag);

    if (max86174_need_gsensor_data(dev)) {
        set_start_gsensor_data_to_hr_sensor_flag(0);
        set_gsensor_irq_count(0);
    }

    if (max86174_is_irq_mode(dev)) {
        sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, false);
    }

    max86174_stop_algo(dev->tag);

    if (sensor_get_sport_status() && dev->tag != TAG_HEART) {
        return max86174Open(get_sensor_device(TAG_HEART));
    }

    if (hr_sensor_power_flag == 0 && max86174_enable_touch_flag == 1) {
        return max86174Open(get_sensor_device(TAG_OFFBODY));
    }

    return IOT_ERR_SUCCESS;
}

static int32_t max86174Open(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }

    //最后一位表示佩戴状态，中断模式下佩戴状态保存在全局变量，只有触发中断时才更新该值。不clear这一状态位。
    reset_hr_sensor_result();
    /*avoid no call close() when app exit. */
    if (hr_sensor_power_flag && max86174_last_device != dev->tag && max86174_last_device != TAG_UNKNOW) {
        hr_sensor_power_flag |= (1 << dev->tag);
        max86174_enable_touch_flag = 0;
        max86174Close(get_sensor_device(max86174_last_device));
    }

    if (max86174_last_device == dev->tag) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] already open!", __func__, dev->tag);
        return IOT_ERR_SUCCESS;
    }

    if (max86174_last_device != TAG_UNKNOW && max86174_last_device != TAG_OFFBODY) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : sensor [%d] open fail! sensor [%d] is open!", __func__, dev->tag, max86174_last_device);
        goto error;
    }

    if (hr_sensor_power_flag && max86174_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    ret = max86174_init_sensor(dev->tag);
    if (ret) {
        goto error;
    }

    hr_sensor_power_flag |= (1 << dev->tag);
    max86174_last_device = dev->tag;
    max86174_data_seq = 0;

    set_cur_heart_rate_sensor(dev->tag);

    if (max86174_is_irq_mode(dev)) {
        sensor_gpio_enable_isr(HR_SENSOR_GPIO_INT1, true);
    }

    max86174_start_algo(dev->tag);

    if (max86174_need_gsensor_data(dev)) {
        set_gsensor_irq_count(0);
        memset(acc_data, 0, sizeof(acc_data));
        acc_num = ACC_MAX_NUM;

        set_start_gsensor_data_to_hr_sensor_flag(1);
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

void max86174_algo_process(SensorType type, SensorDevice *dev)
{
    if (dev != NULL) {
        if (hr_sensor_power_flag & (1 << dev->tag)) {
            bool ret = max86174_raw_data_input_algo(dev);
            if (ret && heartrate_algo_result_cb != NULL) {
                if (dev->tag == TAG_OFFBODY) {
                    update_wear_status_to_ap(dev, true);
                }
                else if (is_valid_hr_result()) {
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

void max86174_algo_stop(SensorType type)
{
    (void)type;
}

static int32_t max86174Control(SensorDevice *dev, int cmd, void *arg)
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
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_POWER:
            if (*param) {
                if (dev->tag == TAG_OFFBODY) {
                    max86174_start_touch_flag = 1;
                    max86174_enable_touch_flag = 1;
                }

                ret = max86174Open(dev);
            }
            else {
                if (dev->tag == TAG_OFFBODY) {
                    max86174_start_touch_flag = 0;
                    max86174_enable_touch_flag = 0;
                }
                else if (max86174_start_touch_flag == 1) {
                    max86174_enable_touch_flag = 1;
                }

                ret = max86174Close(dev);
            }

            break;
        case SENSOR_CTRL_SELF_TEST:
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

            max86174_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            max86174_algo_stop(*(SensorType *)arg);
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

static const SensorOps max86174_ops = {
    .init = max86174Init,
    .io_read_data = max86174_get_ppg_data,
    .control = max86174Control,
};

static const SensorHardWareInfo max86174_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = AFE_I2C_ADDRESS,
    .pin_conf_index = 1,
    .gpio_irq_1 = HR_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 0,
    .chip_id = 0x40U,
};

static SensorInfo max86174_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_FIFO_MODE,
    .hardware_info = &max86174_hw_info,
    .sensor_support_info = 0x4C1,    /*bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode. */
    .sensor_model = HR_SENSOR_MAX86174,
};

SensorDevice max86174_hr = {
    .ops = &max86174_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "max86174",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &max86174_info,
};

SensorDevice max86174_spo2 = {
    .ops = &max86174_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_SPO2,
    .name = "max86174",
    .irq_cb_flag = SENSOR_HR_SENSOR_SPO2_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &max86174_info,
};

SensorDevice max86174_offbody = {
    .ops = &max86174_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "max86174",
    .irq_cb_flag = SENSOR_HR_SENSOR_OFFBODY_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &max86174_info,
};

