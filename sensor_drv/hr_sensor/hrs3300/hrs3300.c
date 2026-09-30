#include "../hr_sensor_list.h"
#include "hrs330x.h"

#ifdef GSENSER_DATA
#include "da215s/da21x_gsensor.h"
#endif

#ifdef USE_HR_SENSOR_HRS3300

static uint16_t timer_index = 0;
static uint8_t hrs3300_open_flag = 0;   //0:close,  1:open.
static uint16_t hrs3300_rawdata[2];
static uint8_t hrs3300_led_on_off;      //0:off. 1:on.

#define HRS3300_POWER_GPIO       GPIO74
#define HRS3300_LED_CTRL_GPIO    GPIO53

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static void hrs3300_led_ctrl_on_off(int on)
{
    sensor_set_gpio_val(HRS3300_LED_CTRL_GPIO, on);
}

static void hrs3300_power_on(void)
{
    sensor_set_gpio_val(HRS3300_POWER_GPIO, GPIO_HIGH);
    hr_sensor_power_on(1);

    sensor_delay_ms(5);    //5ms
}

static void hrs3300_power_off(void)
{
    sensor_set_gpio_val(HRS3300_POWER_GPIO, GPIO_LOW);

    hr_sensor_power_on(0);
}

int hrs330x_i2c_write_reg(uint8_t addr, uint8_t data)
{
    int ret = 0;

#ifdef CUSTOM_PRODUCT_ASR3607_3GELEC
    if (is_asr3607_3gelec_v1r1()) {
        ret = sensor_i2c_write(I2C_MASTER_CI2C0, HRS330X_SLAVE_ADDR, addr, &data, 1);
    }
    else {
        ret = sensor_i2c_write(I2C_MASTER_CI2C3, HRS330X_SLAVE_ADDR, addr, &data, 1);
    }
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrs330x i2c write error!");
        return ret;
    }
#else
    ret = sensor_i2c_write(I2C_MASTER_CI2C3, HRS330X_SLAVE_ADDR, addr, &data, 1);
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrs330x i2c write error!");
        return ret;
    }
#endif
    return 0;
}

int hrs330x_i2c_read_reg(uint8_t addr, uint8_t *data)
{
    int ret = 0;

#ifdef CUSTOM_PRODUCT_ASR3607_3GELEC
    if (is_asr3607_3gelec_v1r1()) {
        ret = sensor_i2c_read(I2C_MASTER_CI2C0, HRS330X_SLAVE_ADDR, (uint16_t)addr, data, 1);
    }
    else {
        ret = sensor_i2c_read(I2C_MASTER_CI2C3, HRS330X_SLAVE_ADDR, (uint16_t)addr, data, 1);
    }
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrs330x i2c read error!");
        return ret;
    }
#else
    ret = sensor_i2c_read(I2C_MASTER_CI2C3, HRS330X_SLAVE_ADDR, (uint16_t)addr, data, 1);
    if (ret < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrs330x i2c read error!");
        return ret;
    }
#endif
    return 0;
}

static int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static int32_t hrs3300_get_raw_data(SensorDevice *dev)
{
    if (hrs3300_open_flag == 0) {
        return -1;
    }

    hrs3300_rawdata[0] = Hrs330x_read_hrs();
    hrs3300_rawdata[1] = Hrs330x_read_als();

    dev->data_buf = hrs3300_rawdata;

    /*
     * First stop timer, then close sensor.
     * Maybe reading data when stop timer, or i2c timeout, so close sensor finish maybe eariler than stop timer finish.
     */
    if (hrs3300_open_flag == 1) {
        hrs3300_led_ctrl_on_off(hrs3300_led_on_off = hrs3300_led_on_off == 0 ? 1 : 0);
    }

    return 0;
}

__attribute__ ((unused))static void hrs3300_set_body_info(uint8_t age, uint8_t height, uint8_t weight, uint8_t gender, uint8_t ref_sbp, uint8_t ref_dbp)
{
    Hrs3300_set_exinf(age, height, weight, gender, ref_sbp, ref_dbp);
}

static void hrs3300_algo_process(SensorType type, SensorDevice *dev)
{
    if (hrs3300_open_flag == 0) {
        return;
    }

    uint8_t hr_data = 0;
    uint8_t dbp_data = 0;
    uint8_t sbp_data = 0;
    hrs3300_results_t alg_results;
    hrs3300_bp_results_t bp_alg_results;

#ifdef GSENSER_DATA
    gsensor_dat_t gsen_buf;
#endif

    if (dev != NULL) {
        uint16_t *data = (uint16_t *)(dev->data_buf);

#ifdef GSENSER_DATA
        da217_read_xyz(&gsen_buf);
        Hrs3300_alg_send_data(data[0], data[1], gsen_buf.x, gsen_buf.y, gsen_buf.z, 0);
#else
        Hrs3300_alg_send_data(data[0], data[1], 0, 0, 0, 0);
#endif

        timer_index++;
        if (timer_index >= 25) {
            timer_index = 0;
            memset(&alg_results, 0x00, sizeof(hrs3300_results_t));
            memset(&bp_alg_results, 0x00, sizeof(hrs3300_bp_results_t));

            /* get result per second */
            alg_results = Hrs3300_alg_get_results();
            bp_alg_results = Hrs3300_alg_get_bp_results();

            if (MSG_NO_TOUCH == alg_results.alg_status) {
                hr_sensor_result[4] = 0;
            }
            else {
                hr_sensor_result[4] = 1;    //touch flag

                if (MSG_HR_READY == alg_results.alg_status) {
                    hr_data = alg_results.hr_result;

                    if ((bp_alg_results.sbp != 0) && (bp_alg_results.dbp != 0)) {
                        sbp_data = bp_alg_results.sbp;
                        dbp_data = bp_alg_results.dbp;
                    }

                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[%s]: alg_status:%d, heart:%d, bp:%d/%d",
                                     __FUNCTION__, alg_results.alg_status, hr_data, bp_alg_results.dbp, bp_alg_results.sbp);
                }
            }

            hr_sensor_result[0] = hr_data;
            hr_sensor_result[2] = dbp_data;
            hr_sensor_result[3] = sbp_data;

            if (heartrate_algo_result_cb != NULL && (dev->tag == TAG_OFFBODY || is_valid_hr_result())) {
                heartrate_algo_result_cb(type, (void *)hr_sensor_result);
            }
        }
    }
}

static void hrs3300_algo_stop(SensorType type)
{
    return;
}

static int32_t hrs3300Close(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    //heart_hrs330x_timer_stop();  /* stop timer when sensor_close(). */
    Hrs3300_alg_close();
    Hrs3300_chip_disable();

    hrs3300_power_off();
    hrs3300_led_ctrl_on_off(0);

    hrs3300_open_flag = 0;

    return IOT_ERR_SUCCESS;
}

static int32_t hrs3300Open(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    memset(hr_sensor_result, 0, sizeof(hr_sensor_result));

    //avoid no call close() when app exit.
    if (hrs3300_open_flag == 1) {
        return IOT_ERR_SUCCESS;
    }

    hrs3300_power_on();

    //chip init
    if (!Hrs330x_chip_init()) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "hrs3300 chip init error!");
        goto error;
    }

    Hrs3300_chip_enable();

    Hrs3300_alg_open();

    set_cur_heart_rate_sensor(dev->tag);

    timer_index = 0;
    hrs3300_open_flag = 1;
    hrs3300_led_on_off = 1;
    hrs3300_led_ctrl_on_off(hrs3300_led_on_off);

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t hrs3300Init(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_mfp_config(dev->info->hardware_info->pin_conf_index, StrongPullUp);

    sensor_set_gpio_direction(HRS3300_POWER_GPIO, GPIO_OUT);

    hrs3300_power_on();

    uint8_t chip_id = 0;
    uint8_t retry_count = 0;

    do {
        chip_id = HRS330X_hrs_pid();
        if (HRS330X_CHIP_ID == chip_id) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : hrs3300 check id ok!", __func__);
            break;
        }
    } while (retry_count++ < 3);

    hrs3300_power_off();

    if (retry_count == 4) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[%s] : hrs3300 check id [%d] error!", __func__, chip_id);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t hrs3300Control(SensorDevice *dev, int cmd, void *arg)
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
                ret = hrs3300Open(dev);
            }
            else {
                ret = hrs3300Close(dev);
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

            hrs3300_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            hrs3300_algo_stop(*(SensorType *)arg);
            break;
        case SENSOR_CTRL_GET_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            *((uint32_t *)arg) = dev->info->sensor_support_info;
            break;
        default:
            break;
    }

    return ret;
}

static void Hrs330x_hrs_data_handler(uint32_t param)
{
    SensorDevice *sensor = get_sensor_device((SensorTag)param);

    sensor_irq_cb_set_flag(sensor);
}

static const SensorOps hrs3300_ops = {
    .init = hrs3300Init,
    .io_read_data = hrs3300_get_raw_data,
    .control = hrs3300Control,
};

static const SensorHardWareInfo hrs330_hw_info = {
    .i2c_dev = I2C_MASTER_CI2C3,
    .slave_addr = HRS330X_SLAVE_ADDR,
    .fifo_max = 0,
    .chip_id = HRS330X_CHIP_ID,
    .pin_conf_index = 2,            /*must init*/
};

static SensorInfo hrs3300_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_POLLING_MODE,
    .sensor_support_info = 0x0A0,   //bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode.
    .hardware_info = &hrs330_hw_info,
};

SensorDevice hrs3300_hr = {
    .ops = &hrs3300_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "hrs3300",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = INVALID_MUTEX_ID,
    .info = &hrs3300_info,
    .polling_timer = NULL,
    .polling_period = HRS330X_TIMER_PERIOD,
    .polling_timer_callback = Hrs330x_hrs_data_handler,
};

SensorDevice hrs3300_offbody = {
    .ops = &hrs3300_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "hrs3300",
    .mutex = INVALID_MUTEX_ID,
    .info = &hrs3300_info,
    .polling_timer = NULL,
};

#endif
