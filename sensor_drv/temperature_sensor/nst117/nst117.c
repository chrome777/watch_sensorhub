#include "temperature_sensor_list.h"
#include "nst117.h"

#ifdef USE_TPS_SENSOR_NST117

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

#ifndef NST117_ENABLE_FLOAT_ADDR
#define NST117_ENABLE_FLOAT_ADDR 1
#endif

/*
 * Default behavior:
 *   - only apply sensor/assembly offset if user configures it;
 *   - do not estimate core/body temperature until body_model_enable is set.
 */
static nst117_temp_calib_t g_nst117_calib = {
    .skin_offset_x1000   = 0,
    .body_gain_x1000     = 1000,
    .body_offset_x1000   = 0,
    .ambient_ref_x1000   = 25000,
    .ambient_coeff_x1000 = 0,
    .body_model_enable   = 0,
};

/*
 * Write one or more bytes to NST117 register.
 */
static int8_t i2c_write_to_nst117(unsigned char wordaddr,
                                  unsigned char *buf,
                                  unsigned char size)
{
    return sensor_i2c_write(nst117_tpsensor.info->hardware_info->i2c_dev,
                            nst117_tpsensor.info->hardware_info->slave_addr,
                            wordaddr,
                            buf,
                            size);
}

/*
 * Read one or more bytes from NST117 register.
 */
static int8_t i2c_read_from_nst117(unsigned char word_addr,
                                   unsigned char *buf,
                                   unsigned char size)
{
    return sensor_i2c_read(nst117_tpsensor.info->hardware_info->i2c_dev,
                           nst117_tpsensor.info->hardware_info->slave_addr,
                           word_addr,
                           buf,
                           size);
}

static int32_t nst117_update_config(uint8_t clear_mask, uint8_t set_mask)
{
    uint8_t cfg = 0;
    int32_t ret;

    ret = i2c_read_from_nst117(NST117_REG_CONFIG, &cfg, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s read config failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    cfg &= ~clear_mask;
    cfg |= set_mask;

    ret = i2c_write_to_nst117(NST117_REG_CONFIG, &cfg, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s write config failed, cfg=0x%02X, ret=%d",
                         __func__, cfg, ret);
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "%s config=0x%02X", __func__, cfg);

    return IOT_ERR_S_SUCCESS;
}

static int32_t nst117_config_continuous_mode(void)
{
    /*
     * Continuous conversion mode:
     *   SD = 0
     *   OS = 0
     *   R1/R0 = 1/1, 12bit resolution
     */
    return nst117_update_config(NST117_CFG_SD |
                                NST117_CFG_OS |
                                NST117_CFG_RES_MASK,
                                NST117_CFG_RES_12BIT);
}

static int32_t nst117_config_shutdown_mode(void)
{
    /*
     * Shutdown mode:
     *   SD = 1
     *   OS = 0
     *   R1/R0 = 1/1, 12bit resolution
     *
     * In shutdown mode, NST117 stops continuous conversion
     * and keeps only serial interface active.
     */
    return nst117_update_config(NST117_CFG_OS |
                                NST117_CFG_RES_MASK,
                                NST117_CFG_SD |
                                NST117_CFG_RES_12BIT);
}

static int32_t nst117_config_one_shot_mode(void)
{
    /*
     * One-shot mode:
     *   SD = 1
     *   OS = 1
     *   R1/R0 = 1/1, 12bit resolution
     *
     * Writing OS=1 starts one conversion when the device is in shutdown.
     * After conversion is complete, NST117 returns to shutdown mode.
     */
    return nst117_update_config(NST117_CFG_RES_MASK,
                                NST117_CFG_SD |
                                NST117_CFG_OS |
                                NST117_CFG_RES_12BIT);
}

/*
 * Configure highest resolution used by the vendor demo: 12 bit, 0.0625 degC/LSB.
 * The demo writes 0x60 to configuration register.
 */
static int32_t nst117_config_12bit(void)
{
    uint8_t cfg = NST117_CFG_RES_12BIT;
    int8_t ret;

    ret = i2c_write_to_nst117(NST117_REG_CONFIG, &cfg, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s write config failed, ret=%d", __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "nst117 config 12bit ok, config=0x%02X", cfg);

    return IOT_ERR_S_SUCCESS;
}

/*
 * Convert NST117 12-bit two's-complement raw register to milli-degree Celsius.
 * Register format:
 *   MSB: T11..T4
 *   LSB: T3..T0, low nibble is zero for 12-bit mode
 * LSB = 0.0625 degC = 62.5 milli-degree Celsius.
 */
static int32_t nst117_convert_raw_to_x1000(uint8_t msb, uint8_t lsb)
{
    uint16_t raw16 = ((uint16_t)msb << 8) | lsb;
    int16_t raw12 = (int16_t)(raw16 >> 4);

    if (raw12 & 0x0800) {
        raw12 |= (int16_t)0xF000;
    }

    return ((int32_t)raw12 * 625) / 10;
}

int32_t nst117_set_temp_calib(const nst117_temp_calib_t *cfg)
{
    if (!cfg) {
        return IOT_ERR_S_FAILURE;
    }

    g_nst117_calib = *cfg;

    if (g_nst117_calib.body_gain_x1000 == 0) {
        g_nst117_calib.body_gain_x1000 = 1000;
    }

    return IOT_ERR_S_SUCCESS;
}

int32_t nst117_get_temp_calib(nst117_temp_calib_t *cfg)
{
    if (!cfg) {
        return IOT_ERR_S_FAILURE;
    }

    *cfg = g_nst117_calib;
    return IOT_ERR_S_SUCCESS;
}

void nst117_reset_temp_calib(void)
{
    g_nst117_calib.skin_offset_x1000 = 0;
    g_nst117_calib.body_gain_x1000 = 1000;
    g_nst117_calib.body_offset_x1000 = 0;
    g_nst117_calib.ambient_ref_x1000 = 25000;
    g_nst117_calib.ambient_coeff_x1000 = 0;
    g_nst117_calib.body_model_enable = 0;
}

int32_t nst117_calc_skin_temp_x1000(int32_t raw_temp_x1000, int32_t *skin_temp_x1000)
{
    if (!skin_temp_x1000) {
        return IOT_ERR_S_FAILURE;
    }

    *skin_temp_x1000 = raw_temp_x1000 + g_nst117_calib.skin_offset_x1000;
    return IOT_ERR_S_SUCCESS;
}

/*
 * Product-level body-temperature estimation interface.
 *
 * This is intentionally a configurable linear model rather than a fixed formula,
 * because wrist temperature is skin temperature and depends on structure,
 * contact pressure, ambient temperature, wind/humidity, clothing and user state.
 *
 * Formula:
 *   body = skin * body_gain / 1000
 *        + body_offset
 *        + ambient_coeff * (ambient_ref - ambient) / 1000
 *
 * Examples:
 *   - Only report skin temperature:
 *       body_model_enable = 0
 *   - One-point wrist-to-axillary compensation:
 *       body_model_enable = 1, body_gain = 1000, body_offset = calibrated_delta
 *   - Add environment compensation:
 *       ambient_coeff > 0, ambient_ref = calibrated ambient reference.
 */
int32_t nst117_calc_body_temp_x1000(int32_t skin_temp_x1000,
                                    int32_t ambient_temp_x1000,
                                    int32_t *body_temp_x1000)
{
    int64_t temp;
    int64_t ambient_term;

    if (!body_temp_x1000) {
        return IOT_ERR_S_FAILURE;
    }

    if (!g_nst117_calib.body_model_enable) {
        *body_temp_x1000 = skin_temp_x1000;
        return IOT_ERR_S_SUCCESS;
    }

    temp = ((int64_t)skin_temp_x1000 * g_nst117_calib.body_gain_x1000) / 1000;
    ambient_term = ((int64_t)g_nst117_calib.ambient_coeff_x1000 *
                    (g_nst117_calib.ambient_ref_x1000 - ambient_temp_x1000)) / 1000;

    temp += g_nst117_calib.body_offset_x1000;
    temp += ambient_term;

    *body_temp_x1000 = (int32_t)temp;
    return IOT_ERR_S_SUCCESS;
}

int32_t nst117_read_temperature_x1000(int32_t *temp_x1000)
{
    uint8_t data[2] = {0};
    int8_t ret;

    if (!temp_x1000) {
        return IOT_ERR_S_FAILURE;
    }

    ret = i2c_read_from_nst117(NST117_REG_TEMP, data, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s read temp failed, ret=%d", __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    *temp_x1000 = nst117_convert_raw_to_x1000(data[0], data[1]);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "nst117 temp raw=[0x%02X 0x%02X], temp=%d.%03d C",
                     data[0], data[1],
                     (*temp_x1000) / 1000,
                     (*temp_x1000) >= 0 ? (*temp_x1000) % 1000 : -((*temp_x1000) % 1000));

    return IOT_ERR_S_SUCCESS;
}

int32_t nst117_read_calibrated_temperature_x1000(int32_t ambient_temp_x1000,
                                                 int32_t *temp_x1000)
{
    int32_t raw_temp_x1000;
    int32_t skin_temp_x1000;
    int32_t ret;

    if (!temp_x1000) {
        return IOT_ERR_S_FAILURE;
    }

    ret = nst117_read_temperature_x1000(&raw_temp_x1000);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = nst117_calc_skin_temp_x1000(raw_temp_x1000, &skin_temp_x1000);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    return nst117_calc_body_temp_x1000(skin_temp_x1000,
                                       ambient_temp_x1000,
                                       temp_x1000);
}

static int32_t nst117_read_data(SensorDevice *dev)
{
    struct sensor_dat_point_t *dst_buf = NULL;
    int32_t temp_x1000 = 0;
    int32_t ret;
    float dot_value = 0.0f;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);
    dev->data_len = 0;

    /* If no ambient sensor is available, pass ambient_ref to disable ambient term. */
    ret = nst117_read_calibrated_temperature_x1000(g_nst117_calib.ambient_ref_x1000,
                                                   &temp_x1000);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    dot_value = (float)temp_x1000 / 1000.0f;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "nst117 read data=%f", dot_value);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "TEMP: %.2f", dot_value);

    dst_buf->axis = SingleAxisSensorEvent;
    dst_buf->fdata = dot_value;
    dev->data_len = 1;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "nst112 ReadData,data = %f\n", dst_buf->fdata);

    return IOT_ERR_SUCCESS;
}

static int32_t nst117_check_chip_id(SensorDevice *dev)
{
    uint8_t product_id = 0;
    int32_t ret;

    if (!dev || !dev->info || !dev->info->hardware_info) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s invalid dev", __func__);
        return IOT_ERR_S_FAILURE;
    }

    ret = i2c_read_from_nst117(NST117_REG_PRODUCT_ID, &product_id, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s read product id failed, addr=0x%02X, ret=0x%X",
                         __func__,
                         dev->info->hardware_info->slave_addr,
                         ret);
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "%s addr=0x%02X, product_id=0x%02X",
                     __func__,
                     dev->info->hardware_info->slave_addr,
                     product_id);

    if ((product_id & NST117_PRODUCT_ID_MASK) != NST117_PRODUCT_ID_VALUE) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s invalid product id, expect high nibble=0x%02X, actual=0x%02X",
                         __func__,
                         NST117_PRODUCT_ID_VALUE,
                         product_id);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t nst117_init(SensorDevice *dev)
{
    if (!dev) {
        goto error;
    }
    temperature_sensor_power_on(1);

    if (nst117_check_chip_id(dev) != IOT_ERR_S_SUCCESS) {
        goto error;
    }

    if (nst117_config_12bit() != IOT_ERR_S_SUCCESS) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;

error:

    temperature_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t nst117_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = nst117_read_data(dev);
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

static int32_t nst117_control(SensorDevice *dev, int cmd, void *arg)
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
                nst117_config_continuous_mode();
            }
            else {
                nst117_config_shutdown_mode();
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

static void nst117_drv_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&nst117_tpsensor);
}

static const SensorOps nst117_ops = {
    .init = nst117_init,
    .io_read_data = nst117_io_read_data,
    .control = nst117_control,
};

static const SensorHardWareInfo nst117_hw_info = {
    .fifo_max = 10,
    .i2c_dev = TEMP_SENSOR_I2C_INDEX,
    .slave_addr = NST117_I2C_ADDR_GND,
    .chip_id = NST117_PRODUCT_ID_VALUE,
};

static SensorInfo nst117_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &nst117_hw_info,
};

SensorDevice nst117_tpsensor = {
    .ops = &nst117_ops,
    .name = "nst117",
    .tag = TAG_TEMPERATURE,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_TEMPERATURE_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &nst117_info,
    .polling_timer = NULL,
    .polling_period = 100,//ms
    .polling_timer_callback = nst117_drv_timer_callback,
};

#endif /* USE_TPS_SENSOR_NST117 */
