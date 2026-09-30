#include "stk33562.h"

#ifdef USE_3IN1_SENSOR_STK33562

static SensorStatusInfo stk33562_power_info;

static uint8_t reg_value = 0;
uint8_t stk3a5x_pid_list[] = { 0x00, 0x51, 0x52, 0x53, 0x54 };

/****************************************************************************************************
* Declaration Initiation Setting
****************************************************************************************************/
/****************************************************************************************************
* Declaration Initiation Setting
****************************************************************************************************/
stk3a5x_register_table stk3a5x_default_register_table[] =
{
#ifdef STK_PS_MULTI_PERSIST
    { STK3A5X_PSCTRL_REG,            (STK3A5X_PS_PRS4 | STK3A5X_PS_IT400) },
#else
    { STK3A5X_PSCTRL_REG,            (STK3A5X_PS_PRS1 | STK3A5X_PS_IT400) },
#endif
    { STK3A5X_ALSCTRL1_REG,          (STK3A5X_ALS_PRS1 | STK3A5X_ALS_IT100) },
    { STK3A5X_LEDCTRL_REG,           STK3A5X_LED_25mA },
    { STK3A5X_WAIT_REG,              STK3A5X_WAIT100 },
    { STK3A5X_GAINCTRL_REG,          STK3A5X_ALS_GAIN128 | STK3A5X_ALSC_GAIN128 | STK3A5X_PS_GAIN16 },
    { 0xDB,                          0x15 },
#ifdef STK_PERIOD_REFRESH
    { 0x4F,                          STK3A5X_INTELL_20 },
#endif
    { 0xA0,                          0x10 },
    { 0xAA,                          STK3A5X_PS_BGIR_THRESHOLD },
#ifdef CONFIG_STK_ALS_DRI
    { 0xF1,                          0x02 },
#endif
    { 0xF6,                          0x82 },
    { 0x81,                          0x03 }
};

stk3a5x_register_table stk3a5x_default_als_thd_table[] =
{
    { STK3A5X_THDH1_ALS_REG, 0x00 },
    { STK3A5X_THDH2_ALS_REG, 0x00 },
    { STK3A5X_THDL1_ALS_REG, 0xFF },
    { STK3A5X_THDL2_ALS_REG, 0xFF }
};

stk3a5x_register_table stk3a5x_default_ps_thd_table[] =
{
    { STK3A5X_THDH1_PS_REG,  0x00 },
    { STK3A5X_THDH2_PS_REG,  0x00 },
    { STK3A5X_THDL1_PS_REG,  0xFF },
    { STK3A5X_THDL2_PS_REG,  0xFF }
};

stk3a5x_register_table stk3a5x_default_otp_table[] =
{
    { 0x93,  0x01 },
    { 0x90,  0x11 },
    { 0x92,  0x01 },
    { 0x93,  0x00 }
};

unsigned int stk_33562_write_register(unsigned char reg_addr, unsigned char data)
{
    int ret = 0;

    ret = sensor_i2c_write(stk33562_sensor.info->hardware_info->i2c_dev, STK33562_FORWARD_SLAVE_ADDR, reg_addr, &data, 1);

    return ret;
}

unsigned int stk_33562_read_register(unsigned char reg_addr, unsigned char *data)
{
    int ret = 0;

    ret = sensor_i2c_read(stk33562_sensor.info->hardware_info->i2c_dev, STK33562_FORWARD_SLAVE_ADDR, reg_addr, data, 1);

    return ret;
}

/****************************************************************************************************
* ALPS setting API
****************************************************************************************************/
static int32_t stk33562_check_pid(void)
{
    uint8_t regData = 0;
    int ret = 0;

    ret = stk_33562_read_register(STK3A5X_PDT_ID_REG, &regData);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "PID = 0x%x\n", regData);

    return regData;
}

static void sensor_3in1_sw_reset(void)
{
    int ret = 0;

    ret = stk_33562_write_register(STK3A5X_SW_RESET_REG, 0x0);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret = 0x%x", __func__, ret);
    }
    sensor_delay_ms(20);
}

static bool sensor_3in1_power_on(int ctl)
{
    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_3IN1);
#else
        stk33562_power_info.sensor_tag = TAG_3IN1;
        stk33562_power_info.on = 1;
#endif
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_3IN1);
#else
        stk33562_power_info.sensor_tag = TAG_3IN1;
        stk33562_power_info.on = 0;
#endif
    }

    return true;
}

void stk_init_reg(void)
{
    int32_t ret = 0;
    uint16_t reg_count, reg_num;
    uint8_t Addr, Data;

    reg_num = sizeof(stk3a5x_default_register_table) / sizeof(stk3a5x_register_table);
    for (reg_count = 0; reg_count < reg_num; reg_count++) {
        Addr = stk3a5x_default_register_table[reg_count].address;
        Data = stk3a5x_default_register_table[reg_count].value;
        ret = stk_33562_write_register(Addr, Data);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
            break;
        }
    }
}

int stk3a5x_enable_ps( bool en)
{
    int ret = 0;

    if (en) {
        reg_value |= STK3A5X_STATE_EN_PS_MASK;
        ret = stk_33562_write_register(STK3A5X_STATE_REG, reg_value);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK3A5X_STATE_REG error ret = 0x%x", __func__, ret);

            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        reg_value &= (~(STK3A5X_STATE_EN_PS_MASK));
        ret = stk_33562_write_register(STK3A5X_STATE_REG, reg_value);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK3A5X_STATE_REG error ret = 0x%x", __func__, ret);

            return IOT_ERR_S_FAILURE;
        }

        ret = stk_33562_write_register(STK3A5X_SW_PDCTRL_REG, 0x0);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK3A5X_SW_PDCTRL_REG error ret = 0x%x", __func__, ret);

            return IOT_ERR_S_FAILURE;
        }
    }

    return ret;
}

int stk3a5x_enable_als( bool en)
{
    int ret = 0;

    if (en) {
        reg_value |= STK3A5X_STATE_EN_ALS_MASK;
        ret = stk_33562_write_register(STK3A5X_STATE_REG, reg_value);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK3A5X_STATE_REG error ret = 0x%x", __func__, ret);

            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        reg_value &= (~(STK3A5X_STATE_EN_ALS_MASK));
        ret = stk_33562_write_register(STK3A5X_STATE_REG, reg_value);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK3A5X_STATE_REG error ret = 0x%x", __func__, ret);

            return IOT_ERR_S_FAILURE;
        }

        ret = stk_33562_write_register(STK3A5X_SW_PDCTRL_REG, 0x0);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write STK3A5X_SW_PDCTRL_REG error ret = 0x%x", __func__, ret);

            return IOT_ERR_S_FAILURE;
        }
    }

    return ret;
}

unsigned int stk3a5x_als_get_data(uint16_t *als_data)
{
    unsigned int ret = 0;
    uint8_t dataL = 0;
    uint8_t dataH = 0;

    ret = stk_33562_read_register(STK3A5X_DATA1_ALS_REG, &dataH);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK3A5X_DATA1_ALS_REG error ret = 0x%x", __func__, ret);
        goto error;
    }
    ret = stk_33562_read_register(STK3A5X_DATA2_ALS_REG, &dataL);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK3A5X_DATA2_ALS_REG error ret = 0x%x", __func__, ret);
        goto error;
    }

    *als_data = dataH << 8 | dataL;

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

unsigned int stk3a5x_ps_get_data(uint16_t *ps_data)
{
    unsigned int ret = 0;
    uint8_t dataL = 0;
    uint8_t dataH = 0;

    ret = stk_33562_read_register(STK3A5X_DATA1_PS_REG, &dataH);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK3A5X_DATA1_PS_REG error ret = 0x%x", __func__, ret);
        goto error;
    }

    ret = stk_33562_read_register(STK3A5X_DATA2_PS_REG, &dataL);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK3A5X_DATA2_PS_REG error ret = 0x%x", __func__, ret);
        goto error;
    }

    *ps_data = dataH << 8 | dataL;

error:
    return ret;
}

static int32_t stk33562_polling_read_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    uint16_t als_raw_data = 0;
    uint16_t ps_raw_data = 0;
    struct sensor_dat_point_t point;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter stk33562_polling_read_data");
    ret = stk3a5x_als_get_data(&als_raw_data);
    ret |= stk3a5x_ps_get_data(&ps_raw_data);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk33562_polling_read_data failed");
        return IOT_ERR_S_FAILURE;
    }
    point.timestamp = sensor_get_ms();
    point.ix = als_raw_data;
    point.iy = ps_raw_data;
    memcpy(dev->data_buf, &point, sizeof(struct sensor_dat_point_t));
    dev->data_len = 1;

    return ret;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t stk33562_init(SensorDevice *dev)
{
    memset(&stk33562_power_info, 0x0, sizeof(stk33562_power_info));
    if (!dev) {
        goto error;
    }

    uint8_t PID;
    uint16_t i = 0, pid_num = (sizeof(stk3a5x_pid_list) / sizeof(stk3a5x_pid_list[0]));

    sensor_3in1_power_on(1);
    sensor_3in1_sw_reset();

    PID = stk33562_check_pid();

    for (i = 0; i < pid_num; i++) {
        if (PID == stk3a5x_pid_list[i]) {
            break;
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk33562_init Chip ID: 0x%02X\n", PID);

    if (i >= pid_num) {

        goto error;
    }
    //init sensor
    stk_init_reg();

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk33562_init");

    return IOT_ERR_SUCCESS;

error:
    sensor_3in1_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t stk33562_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = stk33562_polling_read_data(dev);
            break;
        case SENSOR_FIFO_MODE:

            break;
        case SENSOR_ANYMOTION_INT:
            break;
        default:
            break;
    }

    return ret;
error:

    return ret;
}

static int32_t stk33562_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;
    //uint32_t max_odr = 0;
    //SensorItemInfo *node = NULL;
    uint8_t param = 0;

    if (arg) {
        param = *(uint8_t *)arg;
    }

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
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
            (void)arg;
#if 0
            SENSOR_LL_READ(dev->algo_list, node) {
                if ((node) && (node->odr > max_odr)) {
                    max_odr = node->odr;
                }
            }
            dev->info->odr = max_odr;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s set max odr = %d\n", __func__, max_odr);
#endif

            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_POWER:
            if (param) {
                sensor_3in1_power_on(1);
                stk3a5x_enable_ps(1);
                stk3a5x_enable_als(1);
            }
            else {
                stk3a5x_enable_ps(0);
                stk3a5x_enable_als(0);
                sensor_3in1_power_on(0);
            }
            break;
#if 0
        case SENSOR_CTRL_SELF_TEST:
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            break;
#endif
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            memcpy(arg, &stk33562_power_info, sizeof(stk33562_power_info));
            break;
        default:
            break;
    }

    return ret;
}

static void stk33562_drv_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&stk33562_sensor);
}

static const SensorOps stk33562_ops = {
    .init = stk33562_init,
    .io_read_data = stk33562_io_read_data,
    .control = stk33562_control,
};

static const SensorHardWareInfo stk33562_hw_info = {
    .fifo_max = 10,
    .i2c_dev = _3IN1_SENSOR_I2C_INDEX,
    .slave_addr = STK33562_FORWARD_SLAVE_ADDR,
    .chip_id = 0x51,
    .pin_conf_index = 4, /* the same as ps */
};

static SensorInfo stk33562_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &stk33562_hw_info,
};

SensorDevice stk33562_sensor = {
    .ops = &stk33562_ops,
    .name = "stk33562",
    .tag = TAG_3IN1,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_3IN1_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk33562_info,
    .polling_timer = NULL,
    .polling_period = 100,//ms
    .polling_timer_callback = stk33562_drv_timer_callback,
};
#endif
