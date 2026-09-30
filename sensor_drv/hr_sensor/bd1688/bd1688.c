#include "../hr_sensor_list.h"
#include "BD_health_math.h"
#include "sensor_heartrate_api.h"

#ifdef USE_HR_SENSOR_BD1688

uint16_t bp_data_up, bp_data_down, bp_difdata;
static uint16_t wear_cal_ref1, wear_cal_ref2, ir_cal_data, ir_cal_data2;
static int8_t data_okflag;
static uint16_t bd_hrs_data[40] = { 0 };
static uint32_t bd_data_result[25] = { 0 };
static uint8_t gsensor_data_count = 0;
static uint16_t gsensor_data_buf[100] = { 0 };

static uint8_t bd1688_algo_result_flag = 0;     //0:no result,  1:have result.
static SensorTag bd1688_last_device = TAG_UNKNOW;

#define OFFWRIST_RETRY_TIMES    3
static uint8_t offwrist_status_for_algo[OFFWRIST_RETRY_TIMES];
static uint32_t offwrist_status_cnt;

static sensor_timer_t bd1688_timer;

typedef void (*HeartRateAlgoResult_FUNC)(SensorType type, void *data);
static HeartRateAlgoResult_FUNC heartrate_algo_result_cb = NULL;

static void bd1688_led_ctrl_on_off(int on)
{
    sensor_set_gpio_val(HR_SENSOR_LED_GPIO, on);
}

static int heartrate_algo_result_register(void *cb)
{
    heartrate_algo_result_cb = (HeartRateAlgoResult_FUNC)cb;
    return 0;
}

static uint8_t bd1688_light_leak_Check(void)
{
    uint8_t ret;
    uint16_t c_data1, c_data2;

    ret = BD1688_light_leak_Check(&c_data1, &c_data2);
    if (ret == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 light leak hardware error!");
    }
    else if (ret == 2) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 light leak need calibration!");
    }
    else if (ret > 2) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 light leak issue!");
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688_light_leak_Check, ret:%d, c_data1:%d, c_data1:%d.\n", ret, c_data1, c_data2);

    return ret == 1 ? IOT_ERR_SUCCESS : IOT_ERR_S_FAILURE;
}

/*
 * wear_check run time is 60-70ms.
 * wear_check algo cancel delay time.
 * heart/spo/blood press/sleep state will invoke it
 */
static uint32_t bd1688_wear_check_state(void)
{
    uint8_t wear_check;
    uint16_t out_data[5];
    int i;

    if (hr_sensor_power_flag == 0) {
        wear_check = BD1688_Wear_Check(out_data, wear_cal_ref1, ir_cal_data);
    }
    else {
        if (bd1688_algo_result_flag) {
            for (i = 0; i < OFFWRIST_RETRY_TIMES; i++) {
                if (offwrist_status_for_algo[i] == 2) {
                    break;
                }
            }

            if (i == OFFWRIST_RETRY_TIMES) {
                wear_check = 1;
            }
            else {
                wear_check = 2;
            }

        }
        else {
            wear_check = 2;    //unable judge wear status.
        }
    }

    return wear_check == 2 ? 1 : 0;
}

static int32_t bd1688_set_calibration(Hr_Sensor_Calibration_Data *sensor_calibration_data)
{
    if (sensor_calibration_data == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    int32_t ret;
    uint16_t cal_ref1, cal_ref2, cal_ref3;

    sensor_calibration_data->success_flag = 0;

    ret = BD1688_SENSOR_Cal(&cal_ref1, &cal_ref2, &cal_ref3);
    if (ret != 1) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 ir calibration fail, ret:%d.\n", ret);
        ret = IOT_ERR_S_FAILURE;
        goto exit;
    }
    else {
        sensor_calibration_data->difdata = cal_ref2;
    }

    sensor_calibration_data->success_flag = 1;
    ret = IOT_ERR_SUCCESS;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 calibration, difdata result:%d.\n", sensor_calibration_data->difdata);

exit:

    return ret;
}

static int32_t bd1688_set_ui_calibration(SensorDevice *dev)
{
    int32_t ret = IOT_ERR_S_FAILURE;

    if (dev == NULL) {
        return ret;
    }

    Hr_Sensor_Calibration_Data sensor_calibration_data;

    ret = bd1688_set_calibration(&sensor_calibration_data);
    if (ret == IOT_ERR_SUCCESS) {
        ir_cal_data = sensor_calibration_data.difdata;

        uint32_t write_size = hr_sensor_calibrate_write((uint8_t *)&sensor_calibration_data, sizeof(sensor_calibration_data));
        if (write_size != sizeof(sensor_calibration_data)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 hr_sensor ui calibrate data write nv fail, ret:%d.\n", write_size);
            ret = IOT_ERR_S_FAILURE;
        }
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 hr_sensor ui calibrate fail!\n");
    }

    return ret;
}

static int32_t bd1688_set_factory_calibration(SensorDevice *dev, void *arg)
{
    int32_t ret = IOT_ERR_S_FAILURE;

    if (dev == NULL || arg == NULL) {
        return ret;
    }

    Hr_Sensor_Calibration_Data sensor_calibration_data;

    ret = bd1688_set_calibration(&sensor_calibration_data);
    if (ret == IOT_ERR_S_FAILURE) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 hr_sensor factory calibrate fail!\n");
    }

    memcpy(arg, &sensor_calibration_data, sizeof(Hr_Sensor_Calibration_Data));

    return ret;
}

void Delay_ms(u16 delay_time)
{
    sensor_delay_ms(delay_time);
}

void LED_PWM_On(uint8_t duty_data)
{
    bd1688_led_ctrl_on_off(1);
}

void LED_PWM_Off(void)
{
    bd1688_led_ctrl_on_off(0);
}

uint8_t BD_I2C_Write(uint8_t slave_address, uint8_t cmd_reg, uint8_t data)
{
#ifdef CUSTOM_PRODUCT_ASR3607_3GELEC
    if (is_asr3607_3gelec_v1r1()) {
        if (sensor_i2c_write(HR_SENSOR_I2C_INDEX, slave_address >> 1, cmd_reg, &data, 1) < 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 i2c write error!");
            return 0;
        }
    }
    else {
        if (sensor_i2c_write(HR_SENSOR_I2C_INDEX, slave_address >> 1, cmd_reg, &data, 1) < 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 i2c write error!");
            return 0;
        }
    }
#else
    if (sensor_i2c_write(HR_SENSOR_I2C_INDEX, slave_address >> 1, cmd_reg, &data, 1) < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 i2c write error!");
        return 0;
    }
#endif
    return 1;
}

uint8_t BD_I2C_Read(uint8_t slave_address, uint8_t cmd_reg, uint8_t *state_commu)
{
    if (state_commu == NULL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 state_commu is NULL!");
        return 0;
    }

    uint8_t data = 0;

#ifdef CUSTOM_PRODUCT_ASR3607_3GELEC
    if (is_asr3607_3gelec_v1r1()) {
        if (sensor_i2c_read(HR_SENSOR_I2C_INDEX, slave_address >> 1, (uint16_t)cmd_reg, &data, 1) < 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 i2c read error!");
            *state_commu = 0;
        }
        else {
            *state_commu = 1;
        }
    }
    else {
        if (sensor_i2c_read(HR_SENSOR_I2C_INDEX, slave_address >> 1, (uint16_t)cmd_reg, &data, 1) < 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 i2c read error!");
            *state_commu = 0;
        }
        else {
            *state_commu = 1;
        }
    }
#else
    if (sensor_i2c_read(HR_SENSOR_I2C_INDEX, slave_address >> 1, (uint16_t)cmd_reg, &data, 1) < 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 i2c read error!");
        *state_commu = 0;
    }
    else {
        *state_commu = 1;
    }
#endif
    return data;
}

static int32_t bd1688_get_raw_data(SensorDevice *dev)
{
    if (hr_sensor_power_flag == 0) {
        return -1;
    }

    uint8_t temp = BD_Sensor_Data_Read(bd_hrs_data);    //--0---数据未满一帧,1--满一帧,2--通讯异常

    if (1 == temp) {                                    //---判断一帧数据是否读取完毕
#ifdef GSENSER_DATA
        gsensor_data_count = get_gsensor_data_count_from_hr_ring_buf();
        get_gsensor_data_from_hr_ring_buf(gsensor_data_count, gsensor_data_buf);
#endif
        data_okflag = 1;//---全局标志变量，在一帧数据读完时被置 1
    }

    return 0;
}

static void bd1688_algo_process(SensorType type, SensorDevice *dev)
{
    if (hr_sensor_power_flag == 0) {
        return;
    }

    if (1 == data_okflag) {                             //---判断是否已经接收到一帧数据
        data_okflag = 0;                                //---帧标志清零
        uint8_t temp = BD_health_dyc_pro(8, gsensor_data_count, gsensor_data_buf, bd_hrs_data, bd_data_result);
        if (8 == temp) {                                //--数据处理函数执行 OK
            bd1688_algo_result_flag = 1;
            hr_sensor_result[0] = bd_data_result[0];    //hr
            hr_sensor_result[1] = bd_data_result[3];    //spo2
            hr_sensor_result[2] = bd_data_result[2];    //dbp
            hr_sensor_result[3] = bd_data_result[1];    //sbp

            offwrist_status_for_algo[offwrist_status_cnt % OFFWRIST_RETRY_TIMES] = bd_data_result[4];
            offwrist_status_cnt++;

            if (1 == bd_data_result[4]) {    //touch
                hr_sensor_result[4] = 0;
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, bd1688 is offwrise!", __func__);
            }
            else if (2 == bd_data_result[4]) {
                hr_sensor_result[4] = 1;
            }

            if (heartrate_algo_result_cb != NULL && (dev->tag == TAG_OFFBODY || is_valid_hr_result())) {
                heartrate_algo_result_cb(type, (void *)hr_sensor_result);
            }

            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "hr:%d, spo2:%d, dbp:%d, sbp:%d, touch:%d.", hr_sensor_result[0], hr_sensor_result[1], hr_sensor_result[2], hr_sensor_result[3], hr_sensor_result[4]);
        }
        else {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s, bd1688 is error, ret:%d!", __func__, temp);
        }
    }
}

static void bd1688_algo_stop(SensorType type)
{
    return;
}

static int32_t bd1688Close(SensorDevice *dev)
{
    int32_t ret = IOT_ERR_SUCCESS;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    if (!BD_Sensor_Close()) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 BD_Sensor_Close error!");
        ret |= IOT_ERR_S_FAILURE;
    }

    bd1688_led_ctrl_on_off(0);

    bd1688_algo_result_flag = 0;
    hr_sensor_power_flag &= ~(1 << dev->tag);
    bd1688_last_device = TAG_UNKNOW;

#ifdef GSENSER_DATA
    set_start_gsensor_data_to_hr_sensor_flag(0);
#endif

    return ret;
}

static int32_t bd1688Open(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 cal parameter, ir_cal_data:%d, wear_cal_ref1:%d, wear_cal_ref2:%d.", ir_cal_data, wear_cal_ref1, wear_cal_ref2);

    memset(hr_sensor_result, 0, sizeof(hr_sensor_result));

    if (hr_sensor_power_flag && bd1688_last_device != dev->tag) {
        hr_sensor_power_flag |= (1 << dev->tag);
        bd1688Close(get_sensor_device(bd1688_last_device));
    }
    else if (hr_sensor_power_flag && bd1688_last_device == dev->tag) {
        return IOT_ERR_SUCCESS;
    }

    BD_heartbp_init();

    if (!BD_Sensor_Init()) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 BD_Sensor_Init error!");
        return IOT_ERR_S_FAILURE;
    }

    if (!BD_Sensor_Start(ir_cal_data, ir_cal_data2)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 BD_Sensor_Start error!");
        return IOT_ERR_S_FAILURE;
    }

    set_cur_heart_rate_sensor(dev->tag);

    hr_sensor_power_flag |= (1 << dev->tag);

    bd1688_last_device = dev->tag;

    memset(offwrist_status_for_algo, 0, sizeof(offwrist_status_for_algo));
    offwrist_status_cnt = 0;

#ifdef GSENSER_DATA
    set_start_gsensor_data_to_hr_sensor_flag(1);
#endif

    return IOT_ERR_SUCCESS;
}

static int32_t bd1688Init(SensorDevice *dev)
{
    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_mfp_config(dev->info->hardware_info->pin_conf_index, StrongPullUp);

    sensor_set_gpio_direction(HR_SENSOR_POWER_GPIO, GPIO_OUT);
    sensor_set_gpio_val(HR_SENSOR_POWER_GPIO, GPIO_LOW);

    sensor_set_gpio_direction(HR_SENSOR_LED_GPIO, GPIO_OUT);
    sensor_set_gpio_val(HR_SENSOR_LED_GPIO, GPIO_LOW);

    //bd1688 no chip id. write/read 0x81 to confirm ok or not.
    if (!BD_I2C_Write(BD1688_SLAVE_ADDR << 1, 0x81, 0x55)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 init error!");

        return IOT_ERR_S_FAILURE;
    }

    uint8_t flag;

    if (0x55 != BD_I2C_Read((BD1688_SLAVE_ADDR << 1) | 0x1, 0x81, &flag) || flag != 1) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 init error!");

        return IOT_ERR_S_FAILURE;
    }

    bp_data_up = 2500;      //---脱手检测判断阀值 1，此值要根据实际结构来做调试
    bp_data_down = 21000;   //---脱手检测判断阀值 2，此值要根据实际结构来做调试
    bp_difdata = 2000;      //---脱手检测判断阀值 3，此值要根据实际结构来做

    wear_cal_ref1 = 0;
    wear_cal_ref2 = 0;
    ir_cal_data2 = 0;

    Hr_Sensor_Calibration_Data sensor_calibration_data;
    uint32_t read_size = hr_sensor_calibrate_read((uint8_t *)&sensor_calibration_data, sizeof(sensor_calibration_data));

    if ((read_size == sizeof(sensor_calibration_data)) && (sensor_calibration_data.success_flag == 1)) {
        ir_cal_data = sensor_calibration_data.difdata;
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 read calibrate data fail, ret:%d, success_flag:%d.", read_size, sensor_calibration_data.success_flag);
        ir_cal_data = 0;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "bd1688 init parameter, ir_cal_data:%d.", ir_cal_data);

    return IOT_ERR_SUCCESS;
}

static int32_t bd1688Control(SensorDevice *dev, int cmd, void *arg)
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
                ret = bd1688Open(dev);
            }
            else {
                ret = bd1688Close(dev);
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

            bd1688_algo_process(*(SensorType *)arg, dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            bd1688_algo_stop(*(SensorType *)arg);
            break;
        case SENSOR_CTRL_WEAR_CHECK:
            *param = bd1688_wear_check_state();
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            ret = bd1688_set_factory_calibration(dev, arg);
            break;
        //case SENSOR_CTRL_EXEC_CALIBRATION:
        //ret = bd1688_set_ui_calibration(dev);
        //break;
        case SENSOR_CTRL_LIGHT_LEAK_CHECK:
            ret = bd1688_light_leak_Check();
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

#ifdef SENSOR_HUB_APP
static void bd1688_data_handler(void *arg)
{
    (void)arg;
    hr_sensor_bhp_irq_handler();
}
#else
static void bd1688_data_handler(uint32_t param)
{
    SensorDevice *sensor = get_sensor_device((SensorTag)param);

    sensor_irq_cb_set_flag(sensor);
}
#endif

static const SensorOps bd1688_ops = {
    .init = bd1688Init,
    .io_read_data = bd1688_get_raw_data,
    .control = bd1688Control,
};

static const SensorHardWareInfo bd1688_hw_info = {
    .i2c_dev = HR_SENSOR_I2C_INDEX,
    .slave_addr = BD1688_SLAVE_ADDR,
    .fifo_max = 0,
    .pin_conf_index = 2,            /*must init*/
};

static SensorInfo bd1688_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 100,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &bd1688_hw_info,
    .sensor_support_info = 0x0E0,   //bit7-0: hr, spo2, bp, hrv, rr, rri, pressure, irq_mode.
};

SensorDevice bd1688_hr = {
    .ops = &bd1688_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_HEART,
    .name = "bd1688",
    .irq_cb_flag = SENSOR_HR_SENSOR_HRD_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &bd1688_info,
#ifdef SENSOR_HUB_APP
    .polling_timer = (void *)&bd1688_timer,
#else
    .polling_timer = NULL,
#endif
    .polling_period = BD1688_TIMER_PERIOD,
    .polling_timer_callback = bd1688_data_handler,
};

SensorDevice bd1688_offbody = {
    .ops = &bd1688_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_OFFBODY,
    .name = "bd1688",
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &bd1688_info,
    .polling_timer = NULL,
};

#endif
