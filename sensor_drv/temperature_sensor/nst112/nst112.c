#include "temperature_sensor_list.h"
#include "nst112.h"

#ifdef USE_TPS_SENSOR_NST112

//#define CONFIG_13BIT 1

static int8_t i2c_write_to_nst112(unsigned char wordaddr, unsigned char *buf, unsigned char size)
{
    return sensor_i2c_write(nst112_tpsensor.info->hardware_info->i2c_dev, nst112_tpsensor.info->hardware_info->slave_addr, wordaddr, buf, size);

}
static int8_t i2c_read_from_nst112(unsigned char word_addr, unsigned char *buf, unsigned char size)
{
    return sensor_i2c_read(nst112_tpsensor.info->hardware_info->i2c_dev, nst112_tpsensor.info->hardware_info->slave_addr, word_addr, buf, size);
}

static int read_nst112_function_13bit(float *data)
{
    unsigned int temp_nst112 = 0;
    //unsigned char high_byte, low_byte;
    int ret = 0;
    uint8_t NST112_ARRAY[3];

    if (!data) {
        return IOT_ERR_S_FAILURE;
    }

    ret = i2c_read_from_nst112(NST112_REG_TEMP, &NST112_ARRAY[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read 0x0 error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    /* 在nst112厂商提供的datasheet和驱动代码中未找到这种温度数据计算方式，该方式为"ticwatch"提供的代码实现，自测读取的温度值异常 */
#if 0
    low_byte = NST112_ARRAY[1];
    high_byte = NST112_ARRAY[0] & 0xf8;

    if (high_byte & 0x80) {
        nst112_zero_flag = 1;
        temp_nst112 = (high_byte << 5) + (low_byte >> 3);
        temp_nst112 = ~temp_nst112;
        temp_nst112 += 1;

        dot_value = temp_nst112 * 0.0625;
        dot_value = -dot_value;
    }
    else {
        temp_nst112 = (high_byte << 5) + (low_byte >> 3);
        dot_value = temp_nst112 * 0.0625;
        //NST112_Display_Vlaue = dot_value * 10;
        nst112_zero_flag = 0;
    }
#endif

    /* 参考nst112厂商提供的驱动代码实现 */
    temp_nst112 = NST112_ARRAY[0] << 8 | NST112_ARRAY[1];
    *data = (float)temp_nst112 / 256.0f;

    return IOT_ERR_SUCCESS;
}

/******************************************************************************************************/
/******************************************************************************************************/
static int read_nst112_function_12bit(float *data)
{
    unsigned int temp_nst112 = 0;
    //unsigned char high_byte, low_byte;
    int ret = 0;
    uint8_t NST112_ARRAY[3];

    if (!data) {
        return IOT_ERR_S_FAILURE;
    }

    ret = i2c_read_from_nst112(NST112_REG_TEMP, &NST112_ARRAY[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read 0x0 error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    /* 在nst112厂商提供的datasheet和驱动代码中未找到这种温度数据计算方式，该方式为"ticwatch"提供的代码实现，自测读取的温度值异常 */
#if 0
    low_byte = NST112_ARRAY[1];
    high_byte = NST112_ARRAY[0] & 0xf0;

    if (high_byte & 0x80) {
        nst112_zero_flag = 1;
        temp_nst112 = (high_byte << 4) + (low_byte >> 4);
        temp_nst112 = ~temp_nst112;
        temp_nst112 += 1;

        dot_value = temp_nst112 * 0.0625;
        dot_value = -dot_value;
    }
    else {
        temp_nst112 = (high_byte << 4) + (low_byte >> 4);
        dot_value = temp_nst112 * 0.0625;
        //NST112_Display_Vlaue = dot_value * 10;
        nst112_zero_flag = 0;
    }
#endif

    /* 参考nst112厂商提供的驱动代码实现 */
    temp_nst112 = NST112_ARRAY[0] << 8 | NST112_ARRAY[1];
    *data = (float)temp_nst112 / 256.0f;

    return IOT_ERR_SUCCESS;
}

#ifdef CONFIG_13BIT
static int nst112_config_13bit(void)
{
    uint8_t NST112_CONF[2];
    int ret = 0;

    ret = i2c_read_from_nst112(NST112_REG_CONFIG, &NST112_CONF[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read NST112_REG_CONFIG error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    NST112_CONF[1] |= (0x1 << 4); //extended mode
    ret = i2c_write_to_nst112(NST112_REG_CONFIG, &NST112_CONF[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s write NST112_REG_CONFIG error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}
#endif

static int32_t nst112_open(void)
{
    uint8_t NST112_CONF[2];
    int ret = 0;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);

    /* Instruct sensor to One-shot(OS) Conversion, 28uA type active current begins
     * 14bit continuous 4HZ
     */
    NST112_CONF[0] = 0xE1;
    NST112_CONF[0] = 0xA2;
    ret = i2c_write_to_nst112(NST112_REG_CONFIG, &NST112_CONF[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s i2c_write_to_nst112 error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t nst112_close(void)
{
    uint8_t NST112_CONF[2];
    int ret = 0;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter ", __func__);

    /* Instruct sensor to shutdown, 0.5uA type shutdown current begins */
    NST112_CONF[0] = 0x61;
    NST112_CONF[1] = 0xA2;
    ret = i2c_write_to_nst112( NST112_REG_CONFIG, &NST112_CONF[0], 2);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s i2c_write_to_nst112 error ret = 0x%x", __func__, ret);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t nst112_read_data(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst_buf = NULL;
    float dot_value = 0.0f;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    /* 从shutdown模式切换到one-shot模式，需要等待30ms */
    sensor_delay_ms(30);

    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);
    dev->data_len = 0;

#ifdef CONFIG_13BIT
    if (read_nst112_function_13bit(&dot_value)) {

        return IOT_ERR_S_FAILURE;
    }
#else
    if (read_nst112_function_12bit(&dot_value)) {

        return IOT_ERR_S_FAILURE;
    }
#endif
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "TEMP: %.2f", dot_value);

    dst_buf->axis = SingleAxisSensorEvent;
    dst_buf->fdata = dot_value;
    dev->data_len = 1;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "nst112 ReadData,data = %f\n", dst_buf->fdata);

    return IOT_ERR_SUCCESS;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t nst112_init(SensorDevice *dev)
{
    if (!dev) {
        goto error;
    }
    temperature_sensor_power_on(1);

#ifdef CONFIG_13BIT
    if (nst112_config_13bit()) {

        goto error;
    }
#endif

    return IOT_ERR_S_SUCCESS;

error:

    temperature_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t nst112_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = nst112_read_data(dev);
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

static int32_t nst112_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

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
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            if (*(uint8_t *)arg) {
                temperature_sensor_power_on(1);
                nst112_open();
            }
            else {
                nst112_close();
                temperature_sensor_power_on(0);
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
        case SENSOR_CTRL_EXEC_CALIBRATION:
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            temp_sensor_get_power_info(arg);
            break;
        default:
            break;
    }

    return ret;
}

static void nst112_drv_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&nst112_tpsensor);
}

static const SensorOps nst112_ops = {
    .init = nst112_init,
    .io_read_data = nst112_io_read_data,
    .control = nst112_control,
};

static const SensorHardWareInfo nst112_hw_info = {
    .fifo_max = 10,
    .i2c_dev = TEMP_SENSOR_I2C_INDEX,
    .slave_addr = NST112_I2C_ADDR,
    .chip_id = NST112_CHIP_ID,
};

static SensorInfo nst112_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &nst112_hw_info,
};

SensorDevice nst112_tpsensor = {
    .ops = &nst112_ops,
    .name = "nst112",
    .tag = TAG_TEMPERATURE,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_TEMPERATURE_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &nst112_info,
    .polling_timer = NULL,
    .polling_period = 100,//ms
    .polling_timer_callback = nst112_drv_timer_callback,
};

#endif
