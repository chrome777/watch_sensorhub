#include "stk38860.h"
#include "uv_sensor_list.h"

#ifdef USE_UV_SENSOR_STK38860

/****************************************************************************************************
* Declaration Initiation Setting
****************************************************************************************************/
stk38860_register_table stk3d8x_default_register_table[] =
{
    { STK3D8X_REG_ALSCTRL1,          (STK3D8X_ALS_PRS1  | STK3D8X_ALS_IT100), 0 },
    { STK3D8X_REG_GAINCTRL,          (STK3D8X_ALS_GAIN128_IR_MASK | STK3D8X_ALS_GAIN128), 0 },
    { STK3D8X_REG_WAIT,              0x00, 0 },
#ifdef STK_FIFO_ENABLE
    { STK3D8X_REG_FIFOCTRL1,         STK3D8X_FIFO_SEL_DATA_ALS_UV, 0 },
    { STK3D8X_REG_ALSCTRL2,          (STK3D8X_IT_ALS_SEL_MASK | STK3D8X_ALS_IT576), 0 },
#endif
    { 0xDB,                          0x00, 0 },
    { 0xF6,                          0x09, 0 }
};

uint8_t stk3d8x_pid_list[STK3D8X_PID_LIST_NUM] = { 0x86 };

unsigned int stk38860_write_register(unsigned char reg_addr, unsigned char data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_write(stk38860_sensor.info->hardware_info->i2c_dev, STK38860_FORWARD_SLAVE_ADDR, reg_addr, &data, 1);

    return ret;
}

unsigned int stk38860_read_register(unsigned char reg_addr, unsigned char *data)
{
    unsigned int ret = 0;

    ret = sensor_i2c_read(stk38860_sensor.info->hardware_info->i2c_dev, STK38860_FORWARD_SLAVE_ADDR, reg_addr, data, 1);

    return ret;
}

/****************************************************************************************************
* ALPS setting API
****************************************************************************************************/
static int32_t stk38860_check_pid(void)
{
    uint8_t regData = 0;
    unsigned int ret = 0;

    ret = stk38860_read_register(STK3D8X_REG_PDT_ID, &regData);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "pid = 0x%x\n", regData);

    return regData;
}

static void stk38860_sw_reset(void)
{
    unsigned int ret = 0;

    ret = stk38860_write_register(STK3D8X_REG_SW_RESET, 0x0);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
    }
    sensor_delay_ms(10);
}

void uv_stk_init(void)
{
    int32_t ret = 0;
    uint16_t reg_count, reg_num;
    uint8_t Addr, Data;

    stk38860_sw_reset();
    reg_num = sizeof(stk3d8x_default_register_table) / sizeof(stk38860_register_table);
    for (reg_count = 0; reg_count < reg_num; reg_count++) {
        Addr = stk3d8x_default_register_table[reg_count].address;
        Data = stk3d8x_default_register_table[reg_count].value;
        ret = stk38860_write_register(Addr, Data);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
            break;
        }
    }
}

int uv_enable(void)
{
    uint8_t reg_value = 0;
    unsigned int ret = 0;

    reg_value |= STK3D8X_STATE_EN_ALS_MASK;
    ret = stk38860_write_register(STK3D8X_REG_STATE, reg_value);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

int uv_disable(void)
{
    uint8_t reg_value = 0;
    unsigned int ret = 0;

    reg_value &= (~(STK3D8X_STATE_EN_ALS_MASK));

    ret = stk38860_write_register(STK3D8X_REG_STATE, reg_value);
    ret |= stk38860_write_register( STK3D8X_REG_PDCTRL1, 0x0);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s error ret=0x%x", __func__, ret);
        uv_sensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }

    uv_sensor_power_on(0);

    return IOT_ERR_SUCCESS;
}

unsigned int uv_get_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    uint8_t dataL = 0;
    uint8_t dataH = 0;
    uint16_t uv_data = 0;
    struct sensor_dat_point_t temp_points;
    struct sensor_dat_point_t *dst_buf = NULL;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    dst_buf = dev->data_buf;
    dev->data_len = 0;
    ret = stk38860_read_register(STK3D8X_REG_DATA1_ALS, &dataH);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK3D8X_REG_DATA1_ALS error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    ret = stk38860_read_register(STK3D8X_REG_DATA2_ALS, &dataL);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read STK3D8X_REG_DATA2_ALS error ret=0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    uv_data = dataH << 8 | dataL;
    temp_points.axis = SingleAxisIntSensorEvent;
    temp_points.idata = uv_data;
    dev->data_len = 1;
    memcpy(dst_buf, &temp_points, sizeof(struct sensor_dat_point_t));

    return IOT_ERR_SUCCESS;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t stk38860_init(SensorDevice *dev)
{
    if (!dev) {
        goto error;
    }

    uint8_t PID;
    uint16_t i = 0, pid_num = (sizeof(stk3d8x_pid_list) / sizeof(stk3d8x_pid_list[0]));
    uv_sensor_power_on(1);
    stk38860_sw_reset();

    PID = stk38860_check_pid();

    for (i = 0; i < pid_num; i++) {
        if (PID == stk3d8x_pid_list[i]) {
            break;
        }
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "Chip ID: 0x%02X\n", PID);

    if (i >= pid_num) {

        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "stk38860_init start");
    //init sensor
    uv_stk_init();

    return IOT_ERR_SUCCESS;

error:
    uv_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t stk38860_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = uv_get_data(dev);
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

static int32_t stk38860_control(SensorDevice *dev, int cmd, void *arg)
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
            (void)arg;
            break;
        case SENSOR_CTRL_SET_ODR:
            (void)arg;

            SENSOR_LL_READ(dev->algo_list, node) {
                if ((node) && (node->odr > max_odr)) {
                    max_odr = node->odr;
                }
            }
            dev->info->odr = max_odr;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s set max odr = %d\n", __func__, max_odr);
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
#endif
        case SENSOR_CTRL_SET_POWER:
            if (param) {
                uv_sensor_power_on(1);
                uv_stk_init();
                uv_enable();
            }
            else {
                uv_disable();
                uv_sensor_power_on(0); /* 该函数sensor_init之后并没有关电，在这里把电关掉 */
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
            uv_sensor_get_power_info(arg);
            break;
        default:
            break;
    }

    return ret;
}

static void stk38860_drv_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&stk38860_sensor);
}

static const SensorOps stk38860_ops = {
    .init = stk38860_init,
    .io_read_data = stk38860_io_read_data,
    .control = stk38860_control,
};

static const SensorHardWareInfo stk38860_hw_info = {
    .fifo_max = 10,
    .i2c_dev = UV_SENSOR_I2C_INDEX,
    .slave_addr = STK38860_FORWARD_SLAVE_ADDR,
    .chip_id = 0x86,
    .pin_conf_index = 6,
};

static SensorInfo stk38860_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &stk38860_hw_info,
};

SensorDevice stk38860_sensor = {
    .ops = &stk38860_ops,
    .name = "stk38860",
    .tag = TAG_UV,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_UV_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk38860_info,
    .polling_timer = NULL,
    .polling_period = 100,//ms
    .polling_timer_callback = stk38860_drv_timer_callback,
};
#endif
