#include <string.h>
#include "stk31860.h"
#include "als_list.h"
#include "sensor_als_api.h"

#ifdef USE_ALS_SENSOR_STK31860

/* y = STK31860_RAW_TO_LUX_ALPHA*x, y是矫正后的lux值 */
#define STK31860_RAW_TO_LUX_ALPHA       0.45f /* 原始值data与实测lux值转换得出 */

#undef LOG_TAG
#define LOG_TAG "als_stk31860"

/****************************************************************************************************
* Declaration Initiation Setting
* 积分时间越小越不容易满量程，这里设置较小的积分时间。
****************************************************************************************************/
stk31860_register_table stk318x_default_register_table[] =
{
    { STK3D8X_REG_ALSCTRL1,          (STK3D8X_ALS_PRS1  | STK3D8X_ALS_IT3), 0 },
    { STK3D8X_REG_GAINCTRL,          (STK3D8X_ALS_GAIN128_IR_MASK | STK3D8X_ALS_GAIN128), 0 },
    { STK3D8X_REG_WAIT,              0x00, 0 },
#ifdef STK_FIFO_ENABLE
    { STK3D8X_REG_FIFOCTRL1,         STK3D8X_FIFO_SEL_DATA_ALS_UV, 0 },
#endif
    { STK3D8X_REG_ALSCTRL2,          (STK3D8X_IT_ALS_SEL_MASK | STK3D8X_ALS_IT192), 0 },
    { 0xDB,                          0x00, 0 },
    { 0xF6,                          0x09, 0 }
};

uint8_t stk318x_pid_list[STK318X_PID_LIST_NUM] = { 0x82, 0x83 };

unsigned int stk31860_write_register(unsigned char reg_addr, unsigned char data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_write(stk31860_als_sensor.info->hardware_info->i2c_dev, STK31860_FORWARD_SLAVE_ADDR, reg_addr, &data, 1);

    return ret;
}

unsigned int stk31860_read_register(unsigned char reg_addr, unsigned char *data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_read(stk31860_als_sensor.info->hardware_info->i2c_dev, STK31860_FORWARD_SLAVE_ADDR, reg_addr, data, 1);

    return ret;
}

/****************************************************************************************************
* ALPS setting API
****************************************************************************************************/
static int32_t stk31860_check_pid(uint8_t *regData)
{
    unsigned int ret = 0;

    ret = stk31860_read_register(STK3D8X_REG_PDT_ID, regData);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk31860 read chip id failed ret=0x%x", ret);

        return ret;
    }

    return ret;
}

static void als_sw_reset(void)
{
    unsigned int ret = 0;

    ret = stk31860_write_register(STK3D8X_REG_SW_RESET, 0x0);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk31860 als sw reset failed ret=0x%x", ret);
    }
}

unsigned int als_stk31860_stk_init(void)
{
    unsigned int ret = 0;
    uint16_t reg_count, reg_num;
    uint8_t Addr, Data;

    reg_num = sizeof(stk318x_default_register_table) / sizeof(stk31860_register_table);
    for (reg_count = 0; reg_count < reg_num; reg_count++) {
        Addr = stk318x_default_register_table[reg_count].address;
        Data = stk318x_default_register_table[reg_count].value;
        ret = stk31860_write_register(Addr, Data);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s ALS_writeRegister failed ret=0x%x", __func__, ret);
            break;
        }
    }

    return ret;
}


int32_t als_stk31860_enable(void)
{
    uint8_t reg_value = 0;
    unsigned int ret = 0;

    reg_value |= STK3D8X_STATE_EN_ALS_MASK;
    ret = stk31860_write_register(STK3D8X_REG_STATE, reg_value);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed ret=0x%x", __func__, ret);
    }

    return ret;
}

int32_t als_stk31860_disable(void)
{
    uint8_t reg_value = 0;
    unsigned int ret = 0;

    reg_value &= (~(STK3D8X_STATE_EN_ALS_MASK));

    ret = stk31860_write_register(STK3D8X_REG_STATE, reg_value);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed ret=0x%x", __func__, ret);
    }

    ret = stk31860_write_register(STK3D8X_REG_PDCTRL1, 0x0);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed ret=0x%x", __func__, ret);
    }

    return ret;
}

unsigned int als_stk31860_get_data(uint16_t *ps_data)
{
    unsigned int ret = 0;
    uint8_t dataL = 0;
    uint8_t dataH = 0;

    ret = stk31860_read_register(STK3D8X_REG_DATA1_ALS, &dataH);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed ret=0x%x", __func__, ret);
        *ps_data = 0xFFFF;

        return ret;
    }

    ret = stk31860_read_register(STK3D8X_REG_DATA2_ALS, &dataL);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed ret=0x%x", __func__, ret);
        *ps_data = 0xFFFF;

        return ret;
    }

    *ps_data = dataH << 8 | dataL;

    return ret;
}

static int32_t stk31860_init(SensorDevice *dev)
{
    uint8_t PID;
    uint16_t i = 0, pid_num = (sizeof(stk318x_pid_list) / sizeof(stk318x_pid_list[0]));
    unsigned int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    als_sensor_power_on(1);
    als_sw_reset();

    ret = stk31860_check_pid(&PID);

    for (i = 0; i < pid_num; i++) {
        if (PID == stk318x_pid_list[i]) {
            break;
        }
    }

    if (ret || (i >= pid_num && PID != 0)) { /* workaround sometimes read pid = 0 */
        als_sensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }
    /* Call both init and open functions simultaneously, comment out power off */
    //als_sensor_power_on(0);

    return IOT_ERR_SUCCESS;
}

static int32_t stk31860_open(SensorDevice *dev)
{
    int32_t ret = 0;

    if (!dev) {
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);

    /* Call both init and open functions simultaneously, comment out power off */
    als_sensor_power_on(1);
    als_sw_reset();
    ret = als_stk31860_stk_init();
    if (ret) {
        goto error;
    }

    ret = als_stk31860_enable();
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;

error:

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s init failed ret=0x%x", __func__, ret);
    als_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t stk31860_close(SensorDevice *dev)
{
    int32_t ret = 0;

    if (!dev) {
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);
    ret = als_stk31860_disable();
    if (ret) {
        goto error;
    }
    als_sensor_power_on(0);

    return IOT_ERR_SUCCESS;
error:
    als_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t stk31860_io_read_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    uint16_t als_raw_data = 0;

    struct sensor_dat_point_t *point = (struct sensor_dat_point_t *)(dev->data_buf);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);
    ret = als_stk31860_get_data(&als_raw_data);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get data failed", __func__);

        return IOT_ERR_S_FAILURE;
    }
    point->timestamp = sensor_get_ms();

    point->ix = (int)((float)als_raw_data * STK31860_RAW_TO_LUX_ALPHA); /* 单位lux值 */

    dev->data_len = 1;

    return IOT_ERR_SUCCESS;
}

static int32_t stk31860_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;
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
#if 0
        case SENSOR_CTRL_SET_RANGE:
            break;
        case SENSOR_CTRL_SET_ODR:
            break;
        case SENSOR_CTRL_SET_MODE:
            break;
#endif
        case SENSOR_CTRL_SET_POWER:
            if (param) {
                ret = stk31860_open(dev);
            }
            else {
                ret = stk31860_close(dev);
            }
            break;
#if 0
        case SENSOR_CTRL_SELF_TEST:
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            break;
        case SENSOR_CTRL_ALGO_INIT:
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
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
            als_sensor_get_power_info(arg);
            break;
        default:
            break;
    }

    return ret;
}

static void stk31860_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    sensor_irq_cb_set_flag(&stk31860_als_sensor);
}

static const SensorOps stk31860_ops = {
    .init = stk31860_init,
    .io_read_data = stk31860_io_read_data,
    .control = stk31860_control,
};

static const SensorHardWareInfo stk31860_hw_info = {
    .i2c_dev = ALS_SENSOR_I2C_INDEX,
    .slave_addr = STK31860_FORWARD_SLAVE_ADDR,
    .pin_conf_index = 4,
    .gpio_irq_1 = ALS_SNESOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 10,
    .chip_id = 0x68,
};

static SensorInfo stk31860_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 10,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &stk31860_hw_info,
};

SensorDevice stk31860_als_sensor = {
    .ops = &stk31860_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_ALS,
    .name = "stk31860",
    .irq_cb_flag = SENSOR_ALS_SENSOR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk31860_info,
    .polling_timer = NULL,
    .polling_period = ALS_TIMER_PERIOD,
    .polling_timer_callback = stk31860_data_handler,
};
#endif
