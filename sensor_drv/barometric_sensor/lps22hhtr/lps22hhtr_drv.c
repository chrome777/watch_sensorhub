#include "LPS22HHTR_reg.h"
#include "barometric_sensor_list.h"

#ifdef USE_BARO_SENSOR_LPS22HHTR

#define LPS22HHTR_MAX_FIFO_LEN 32

/* Private variables ---------------------------------------------------------*/
lps22hh_ctx_t lps22hh_dev_ctx;

static int lps22hhtr_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;
    int ret = IOT_ERR_SUCCESS;

    if (on) {
        barosensor_power_on(1);
    }
    else {
        ret = lps22hh_data_rate_set(&lps22hh_dev_ctx, LPS22HH_POWER_DOWN);
        barosensor_power_on(0);
        dev->old_timestamp = 0;
    }

    return ret;
}

static int32_t platform_write(void *handle, uint8_t Reg, uint8_t *Bufp,
                              uint16_t len)
{
    (void)handle;

    return sensor_i2c_write(lps22hhtr_sensor.info->hardware_info->i2c_dev, LPS22HH_I2C_ADDR, Reg, Bufp, len);
}

static int32_t platform_read(void *handle, uint8_t Reg, uint8_t *Bufp,
                             uint16_t len)
{
    (void)handle;

    return sensor_i2c_read(lps22hhtr_sensor.info->hardware_info->i2c_dev, LPS22HH_I2C_ADDR, Reg, Bufp, len);
}

static int32_t lps22hhtr_pin_int_route_cfg(uint8_t f_full, uint8_t f_wtm, uint8_t f_ovr, uint8_t drdy, uint8_t int_s)
{
    int32_t ret = 0;
    lps22hh_ctrl_reg3_t ctrl_reg3;

    ctrl_reg3.int_f_full = f_full;
    ctrl_reg3.int_f_wtm = f_wtm;
    ctrl_reg3.int_f_ovr = f_ovr;
    ctrl_reg3.drdy = drdy;
    ctrl_reg3.int_s = int_s;
    ret = lps22hh_pin_int_route_set(&lps22hh_dev_ctx, &ctrl_reg3);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s failed! ret=0x%x", __func__, ret);
    }

    return ret;
}

static int32_t lps22hhtr_int_pin_cfg(void)
{
    int32_t ret = 0;

    ret = lps22hh_pin_mode_set(&lps22hh_dev_ctx, LPS22HH_PUSH_PULL);

    if (ret) {

        return IOT_ERR_S_FAILURE;
    }
    ret = lps22hh_pin_polarity_set(&lps22hh_dev_ctx, LPS22HH_ACTIVE_HIGH);

    if (ret) {

        return IOT_ERR_S_FAILURE;
    }
    ret = lps22hhtr_pin_int_route_cfg(1, 1, 1, 0, 0);//Set interrupt event f_full, f_wtm, f_ovr, drdy, int_s

    if (ret) {

        return IOT_ERR_S_FAILURE;
    }

    return ret;
}

static int32_t lps22hhtr_fifo_cfg(lps22hh_f_mode_t mode, uint8_t wm_level)
{
    int32_t ret = 0;

    ret = lps22hh_fifo_mode_set(&lps22hh_dev_ctx, mode);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lps22hhtr set fifo mode failed! ret=0x%x", ret);

        return IOT_ERR_S_FAILURE;
    }

    if ((wm_level > 0) && (wm_level <= 128)) {
        ret = lps22hh_fifo_watermark_set(&lps22hh_dev_ctx, wm_level);

        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lps22hhtr set watermark level failed! ret=0x%x", ret);

            return IOT_ERR_S_FAILURE;
        }
    }
    else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lps22hhtr watermark level invalid!");

        return IOT_ERR_S_FAILURE;
    }

    lps22hhtr_int_pin_cfg();

    return ret;
}

static int32_t lps22hhtr_set_data_frequency(uint8_t frequecny)
{
    int32_t ret;

    /* low noise only used odr larger than 100HZ, low current mode is power saving */
    switch (frequecny) {
        case 10:
            ret = lps22hh_data_rate_set(&lps22hh_dev_ctx, LPS22HH_10_Hz);
            break;
        case 25:
            ret = lps22hh_data_rate_set(&lps22hh_dev_ctx, LPS22HH_25_Hz);
            break;
        case 50:
            ret = lps22hh_data_rate_set(&lps22hh_dev_ctx, LPS22HH_50_Hz);
            break;
        case 100:
            ret = lps22hh_data_rate_set(&lps22hh_dev_ctx, LPS22HH_100_Hz);
            break;
        default:
            ret = lps22hh_data_rate_set(&lps22hh_dev_ctx, LPS22HH_10_Hz);
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lps22hhtr set data frequency error,frequency = %d", frequecny);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lps22hhtr_reg_init(void)
{
    int ret = 0;
    uint8_t rst = 0;

    /*Restore default configuration*/
    ret = lps22hh_reset_set(&lps22hh_dev_ctx, PROPERTY_ENABLE);

    if (ret) {

        return IOT_ERR_S_FAILURE;
    }
    do {
        lps22hh_reset_get(&lps22hh_dev_ctx, &rst);

        if (ret) {

            return IOT_ERR_S_FAILURE;
        }
    } while (rst);

    return IOT_ERR_SUCCESS;
}

static int32_t lps22hhtr_fifo_read_data(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    uint32_t data_raw_pressure;
    uint16_t data_raw_temperature;
    float pressure_hPa = 0.0f;
    float temperature_degC = 0.0f;

    int32_t ret = 0;
    uint8_t data_number = 0;
    uint8_t i;
    struct sensor_dat_point_t *dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);

    dev->data_len = 0;

    ret = lps22hh_fifo_data_level_get(&lps22hh_dev_ctx, &data_number);
    if ((data_number == 0) || (ret)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "enter lps22htr fifo read data number failed\n");
        return IOT_ERR_S_FAILURE;
    }

    if (data_number >= LPS22HHTR_MAX_FIFO_LEN) {
        data_number = LPS22HHTR_MAX_FIFO_LEN;
    }

    int data_size = data_number * 5;
    int buf_size = round_up(data_size, __DMA_ALIGNED_LINE_SIZE);
    uint8_t raw_buf[buf_size] __attribute__((aligned(32))); /* byte0 press_xl, byte1 press_l, byte2 press_h, byte3 temp_l, byte4 temp_h */
    lps22hh_fifo_data_t *data_p = NULL;

    data_p = (lps22hh_fifo_data_t *)raw_buf;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter lps22htr fifo read data, data_number = %d\n", data_number);
    update_sensor_dev_interval_time(dev, data_number);

    ret =  lps22hh_read_reg(&lps22hh_dev_ctx, LPS22HH_FIFO_DATA_OUT_PRESS_XL, raw_buf, data_size);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "enter lps22htr fifo read LPS22HH_FIFO_DATA_OUT_PRESS_XL failed\n");
        goto error;
    }

    cur_time_ns = dev->new_timestamp - data_number * dev->interval_time;

    for (i = 0; i < data_number; i++) {
        data_raw_pressure = data_p->press_h << 16 | data_p->press_l << 8 | data_p->press_xl;
        pressure_hPa = lps22hh_from_lsb_to_hpa(data_raw_pressure);

        if (((int)pressure_hPa <= BARO_PRESSURE_MIN_HPA) || ((int)pressure_hPa >= BARO_PRESSURE_MAX_HPA)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "enter lps22htr fifo read value over range\n");
            goto error;
        }

        data_raw_temperature = data_p->temp_h << 8 | data_p->temp_l;
        temperature_degC = lps22hh_from_lsb_to_celsius(data_raw_temperature);
        dst_buf->timestamp = cur_time_ns;
        dst_buf->axis = SensorAxisBarometer;
        dst_buf->x = pressure_hPa + get_baro_offset_value();
        dst_buf->y = temperature_degC;
        dst_buf->z = barosensor_calculate_altitude(dst_buf->x); /* z定义为海拔高度值 */

        cur_time_ns += dev->interval_time;
        dst_buf++;
        dev->data_len++;
        if (dev->data_len >= LPS22HHTR_MAX_FIFO_LEN) {
            dev->data_len = 0;
        }

        data_p++;
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22hhtr baro_start_time = %lld, pressure = %f, temperature_degc = %f\n",dst_buf->timestamp, pressure_hPa, temperature_degC);
    }
    dev->old_timestamp = cur_time_ns;

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lps22hhtr_polling_read_data(SensorDevice *dev)
{
    uint32_t data_raw_pressure;
    uint16_t data_raw_temperature;
    float pressure_hPa = 0.0f;
    float temperature_degC = 0.0f;

    lps22hh_reg_t reg;
    struct sensor_dat_point_t *point = NULL;

    point = (struct sensor_dat_point_t *)(dev->data_buf);

    /* Read output only if new value is available */
    lps22hh_read_reg(&lps22hh_dev_ctx, LPS22HH_STATUS, (uint8_t *)&reg, 1);

    if (reg.status.p_da) {
        memset(&data_raw_pressure, 0x00, sizeof(uint32_t));
        lps22hh_pressure_raw_get(&lps22hh_dev_ctx, (uint8_t *)&data_raw_pressure);
        pressure_hPa = lps22hh_from_lsb_to_hpa(data_raw_pressure);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22hhtr pressure [hPa]:%6.2f\r\n", pressure_hPa);
    }

    if (((int)pressure_hPa <= BARO_PRESSURE_MIN_HPA) || ((int)pressure_hPa >= BARO_PRESSURE_MAX_HPA)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "enter lps22htr fifo read value over range\n");
        goto error;
    }

    if (reg.status.t_da) {
        memset(&data_raw_temperature, 0x00, sizeof(int16_t));
        lps22hh_temperature_raw_get(&lps22hh_dev_ctx, (uint8_t *)&data_raw_temperature);
        temperature_degC = lps22hh_from_lsb_to_celsius(data_raw_temperature);
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22hhtr temperature [degC]:%6.2f\r\n", temperature_degC );
    }
    point->timestamp = sensor_get_ms();
    point->axis = SensorAxisBarometer;
    point->x = pressure_hPa + get_baro_offset_value();
    point->y = temperature_degC;
    point->z = barosensor_calculate_altitude(point->x); /* z定义为海拔高度值 */

    dev->data_len = 1;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22hhtr pressure = %f, temperature_degc = %f\n", pressure_hPa, temperature_degC);

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t lps22hhtr_init(SensorDevice *dev)
{
    uint8_t whoamI = 0;

    if (!dev) {
        goto error;
    }
    int32_t ret = 0;
    barosensor_power_on(1);//ldo9 set on
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22hhtr Init enter!");
    lps22hh_dev_ctx.write_reg = platform_write;
    lps22hh_dev_ctx.read_reg = platform_read;

    /*Check device ID*/
    whoamI = 0;
    ret = lps22hh_device_id_get(&lps22hh_dev_ctx, &whoamI);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lps22h read chip id failed! ret=0x%x", ret);
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22h read chip id is 0x%x", whoamI);

    if (whoamI != LPS22HH_ID) {
        goto error;
    }

    ret = lps22hhtr_reg_init();

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lps22h reg init failed! ret=0x%x", ret);
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lps22hhtr Init Done!");

    return IOT_ERR_SUCCESS;

error:
    barosensor_power_on(0);//ldo9 set off

    return IOT_ERR_S_FAILURE;
}

static int32_t lps22hhtr_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = lps22hhtr_polling_read_data(dev);
            break;
        case SENSOR_FIFO_MODE:
            ret = lps22hhtr_fifo_read_data(dev);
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

static int32_t lps22hhtr_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;
    uint32_t max_odr = 0;
    SensorItemInfo *node = NULL;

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
            SENSOR_LL_READ(dev->algo_list, node) {
                if ((node) && (node->odr > max_odr)) {
                    max_odr = node->odr;
                }
            }

            if (max_odr != 0) {
                dev->info->odr = max_odr;
            }
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s set max odr = %d\n", __func__, max_odr);
            ret = lps22hhtr_set_data_frequency(dev->info->odr);
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            if (dev->info->work_mode == SENSOR_FIFO_MODE) {
                ret = lps22hhtr_fifo_cfg(LPS22HH_STREAM_MODE, dev->info->fifo_wm);
            }
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = lps22hhtr_set_power(dev, *(uint8_t *)arg);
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
#endif
        case SENSOR_CTRL_EXEC_CALIBRATION:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            uint32_t ambient_air_pressure = *(uint32_t *)arg;
            ret = calculate_baro_offset_value(dev, ambient_air_pressure, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
            if (data->baro_success_flag != 1) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            set_baro_offset_value(data->baro_offset_value);
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            barosensor_get_power_info(arg);
            break;
        default:
            break;
    }

    return ret;
}

static void lps22hhtr_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    lps22hhtr_sensor.new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(&lps22hhtr_sensor);
}

static const SensorOps lps22hhtr_ops = {
    .init = lps22hhtr_init,
    .io_read_data = lps22hhtr_io_read_data,
    .control = lps22hhtr_control,
};

static const SensorHardWareInfo lps22hhtr_hw_info = {
    .i2c_dev = BARO_SENSOR_I2C_INDEX,
    .slave_addr = LPS22HH_I2C_ADDR,
    .chip_id = LPS22HH_ID,
    .gpio_irq_1 = BARO_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = LPS22HHTR_MAX_FIFO_LEN,
    .pin_conf_index = 5,
};

static SensorInfo lps22hhtr_info = {
    .fifo_wm = 10,
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_FIFO_MODE,
    .hardware_info = &lps22hhtr_hw_info,
};

//气压计，25HZ或者 50HZ， 跌倒算法指定用25Hz
SensorDevice lps22hhtr_sensor = {
    .ops = &lps22hhtr_ops,
    .name = "lps22hhtr",
    .tag = TAG_BAROMETER,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_BARO_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lps22hhtr_info,
    .polling_timer = NULL,
    .polling_period = 40, /* 单位ms，相当25HZ， SENSOR_FIFO_POLLING 模式时默认设定400，SENSOR_POLLONG_MODE模式时默认设定40 */
    .polling_timer_callback = lps22hhtr_data_handler,
};
#endif
