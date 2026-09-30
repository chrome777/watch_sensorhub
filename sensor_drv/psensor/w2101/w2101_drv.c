#include "w2101_drv.h"

#ifdef USE_PS_SENSOR_W2101

static SensorStatusInfo w2101_power_info;

stkw2101_register_table stkw2101_default_register_table[] = {
    //set Wait = 49.92ms, wait register value multiple 0.768ms
    { W2101_REG_WAIT_H, 0x00 },
    { W2101_REG_WAIT_L, 0x41 },

    //set IT = 6us, IT register value  mutiple 3us
    { W2101_REG_IT, W2101_IT_24US },

    //set to segment_A mode and 8 cycles
    { W2101_REG_SEG, W2101_SEG_PSMODE_ALTER_SEG | 0x7 },
    //total IT = 6us * 8 = 48us

    //Integration capacitor setting
    { W2101_REG_IT_CAP, W2101_REG_IT_CAP_300TF },

    //set Gain = 16X
    { W2101_REG_GAIN, W2101_GAIN_16X },

    //set IRDR = 10.9mA , IRDR= (W2101_REG_IRDR + 1) * 1.5625mA
    { W2101_REG_IRDR, 0x06 },

    //set global AVG
    { W2101_REG_CALC1, W2101_REG_CALC1_GLOBAL_AVG },
    { W2101_REG_CALC3, W2101_REG_CALC3_GLOBAL_DIV_8 },

    //Threshold
    //Near threshold =0x07D0
    { W2101_REG_THDH1, 0x7 },
    { W2101_REG_THDH2, 0xD0 },

    //Far threshold =0x00C8
    { W2101_REG_THDL1, 0x0 },
    { W2101_REG_THDL2, 0xC8 },

#ifdef EN_SAI
    //Remember clear interrupt flag when interrupt after sleep
    { W2101_REG_INTCFG1, W2101_EN_SAI },
#endif

    //Enable Near/Far intterupt & mapping to interrupt
    { W2101_REG_INTCFG2, W2101_REG_CALC2_LOCAL_DIV_3 },

    //Watchdog , avoid i2c lock
    { W2101_REG_I2C_WDT, W2101_I2C_WDT_EN }
};

unsigned int stk_write_register(unsigned char reg_addr, unsigned char data)
{
    int ret = 0;

    ret = sensor_i2c_write(w2101_psensor.info->hardware_info->i2c_dev, W2101_FORWARD_SLAVE_ADDR, reg_addr, &data, 1);

    return ret;
}

unsigned int stk_read_register(unsigned char reg_addr, unsigned char *data)
{
    int ret = 0;

    ret = sensor_i2c_read(w2101_psensor.info->hardware_info->i2c_dev, W2101_FORWARD_SLAVE_ADDR, reg_addr, data, 1);

    return ret;
}

static void sw_reset(void)
{
    int ret = 0;

    ret = stk_write_register(W2101_REG_SWRST, W2101_SWRST_VAL);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
    }
    sensor_delay_ms(10);
}

static int psensor_power_on(int ctl)
{
    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_PROXIMITY);
#else
        w2101_power_info.on = 1;
        w2101_power_info.sensor_tag = TAG_PS;
#endif
        sw_reset();
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_PROXIMITY);
#else
        w2101_power_info.on = 0;
        w2101_power_info.sensor_tag = TAG_PS;
#endif
    }

    return 0;
}

void ps_init(void)
{
    uint8_t RegCount, RegIndex;
    uint8_t Addr, Data;

    RegCount = sizeof(stkw2101_default_register_table) / sizeof(stkw2101_register_table);
    for (RegIndex = 0; RegIndex < RegCount; RegIndex++) {
        Addr = stkw2101_default_register_table[RegIndex].address;
        Data = stkw2101_default_register_table[RegIndex].value;
        stk_write_register(Addr, Data);
    }
}

uint8_t get_chip_id(void)
{
    uint8_t regData = 0;
    int ret = 0;

    ret = stk_read_register(W2101_REG_CHIPID, &regData);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "pid = 0x%02X", regData);
    }

    return regData;
}

uint8_t ps_flag(void)
{
    uint8_t regData = 0;
    int ret = 0;

    ret = stk_read_register(W2101_REG_INTFLG, &regData);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read w2101 reg intflg error ret = 0x%x", __func__, ret);
    }

    return regData;
}

void ps_enable(void)
{
    int ret = 0;

    ret = stk_write_register(W2101_REG_INTCFG2, W2101_REG_CALC2_LOCAL_DIV_3);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write intcfg2 error ret = 0x%x", __func__, ret);

        return;
    }
    ret = stk_write_register(W2101_REG_STATE, W2101_EN_PS | W2101_FAR_PD);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write reg state error ret = 0x%x", __func__, ret);
    }
}

void ps_disable(void)
{
    int ret = 0;

    ret = stk_write_register(W2101_REG_STATE, W2101_FAR_PD);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write reg state = 0x%x", __func__, ret);

        return;
    }
    ret = stk_write_register(W2101_REG_INTCFG2, W2101_REG_CALC2_LOCAL_DIV_1);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write reg intcfg2 error ret = 0x%x", __func__, ret);
    }
}

unsigned int ps_get_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    uint8_t dataL = 0;
    uint8_t dataH = 0;
    uint16_t ps_data = 0;
    struct sensor_dat_point_t temp_points;
    struct sensor_dat_point_t *dst_buf = NULL;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    dst_buf = dev->data_buf;
    dev->data_len = 0;

    ret = stk_read_register(W2101_REG_DATAH, &dataH);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read reg datah error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }
    ret = stk_read_register(W2101_REG_DATAL, &dataL);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read reg datal error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    ps_data = dataH << 8 | dataL;
    temp_points.axis = SingleAxisIntSensorEvent;
    temp_points.idata = ps_data;
    dev->data_len = 1;
    memcpy(dst_buf, &temp_points, sizeof(struct sensor_dat_point_t));

    return ret;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t w2101_init(SensorDevice *dev)
{
    uint8_t PID = 0;
    uint8_t count = 0;

    memset(&w2101_power_info, 0x0, sizeof(w2101_power_info));

    if (!dev) {
        goto error;
    }
    psensor_power_on(1);
    sw_reset();

retry:
    PID = get_chip_id();

    if (PID != 0x54) {
        count++;

        if (count < 2) {
            goto retry;
        }

        goto error;
    }
    ps_enable();
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "init start \n");
    //init sensor
    ps_init();

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Chip ID: 0x%02X", PID);

    return IOT_ERR_SUCCESS;

error:
    psensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t w2101_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = ps_get_data(dev);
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

static int32_t w2101_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;
    //uint32_t max_odr = 0;
    //SensorItemInfo *node = NULL;
    uint32_t param = 0;

    if (arg) {
        param = *(uint32_t *)arg;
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
            break;
        case SENSOR_CTRL_SET_ODR:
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
            ps_enable();
            break;
        case SENSOR_CTRL_SET_POWER:
            if (param) {
                ret = psensor_power_on(1);
            }
            else {
                ps_disable();
                psensor_power_on(0);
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

            memcpy(arg, &w2101_power_info, sizeof(w2101_power_info));
            break;
        default:
            break;
    }

    return ret;
}

static void w2101_drv_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&w2101_psensor);
}

static const SensorOps w2101_ops = {
    .init = w2101_init,
    .io_read_data = w2101_io_read_data,
    .control = w2101_control,
};

static const SensorHardWareInfo w2101_hw_info = {
    .fifo_max = 10,
    .i2c_dev = PSENSOR_I2C_INDEX,
    .slave_addr = 0x58,
    .chip_id = 0x54,
};

static SensorInfo w2101_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &w2101_hw_info,
};

SensorDevice w2101_psensor = {
    .ops = &w2101_ops,
    .name = "W2101",
    .tag = TAG_PS,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_PS_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &w2101_info,
    .polling_timer = NULL,
    .polling_period = 100,//ms
    .polling_timer_callback = w2101_drv_timer_callback,
};
#endif
