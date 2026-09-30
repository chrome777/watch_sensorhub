#include "mspc110_reg.h"
#include "mspc110_drv.h"
#include "mspc110_alg_interface.h"
#include "barometric_sensor_list.h"

/* **********************************************************************
 * polling模式下可以正常工作
 * fifo+int模式下无法工作，主要是由于该芯片设计中断脚悬空，没有中断功能
 * 默认使用fifo+polling的模式工作，polling周期由订阅者通过odr参数设定
 *************************************************************************/

#ifdef USE_BARO_SENSOR_MSPC110

static int msp110_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;
    int ret = IOT_ERR_SUCCESS;
    uint8_t otp_data[I2C_DMA_MIN_BUF_SIZE] __attribute__((aligned(32)));
    int otp_data_size = 16;

    if (on) {
        barosensor_power_on(1);
        /* 读取OTP的校准系数值 */
        ret = mspc110_read_otp_cfg_data(otp_data, otp_data_size);
        /* 将读到的OTP的校准系数值设置到全局变量中去用于后续压力、温度的原始值转换为hpa和摄氏度 */
        mspc110_ads1_init(otp_data);
    }
    else {
        ret = mspc110_software_reset();/* datasheet上未找到power down寄存器，恢复默认值*/
        barosensor_power_on(0);
        dev->old_timestamp = 0;
    }

    return ret;
}

static int32_t msp110_set_data_frequency(uint8_t frequecny)
{
    /* 由于msp110仅支持1 2 4 8 16 32 64 128的数据更新频率,这与所需要的polling周期不一致。
     * 只能设定接近的odr频率参数，后续可根据需要实现软件的降频率方法。
     */
    int32_t ret;

    switch (frequecny) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            ret = mspc110_work_odr_set(ODR_8HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_15HZ:
            ret = mspc110_work_odr_set(ODR_16HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            ret = mspc110_work_odr_set(ODR_32HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            ret = mspc110_work_odr_set(ODR_64HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            ret = mspc110_work_odr_set(ODR_128HZ);
            break;
        default:
            ret = mspc110_work_odr_set(ODR_32HZ);
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "msp110 set data frequency error,frequency = %d", frequecny);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t msp110_fifo_cfg(msp110_fifo_mode_t mode, uint8_t wm_level)
{
    int32_t ret = 0;
    mspc110_reg_64_value_t value;

    ret = mspc110_set_fifo_mode(mode);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 set fifo mode failed, mode = %d", mode);
        goto error;
    }

    ret = mspc110_set_fifo_water_mark(wm_level);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 set fifo water mark failed, wm_level = %d", wm_level);
        goto error;
    }

    /* 中断脚配置没有作用，此芯片中断脚悬空没有中断功能 */
    value.fifo_full_int = 1;
    value.fifo_wtm_int = 1;
    value.int_lvl = 1;
    value.int_od = 1;
    value.pdrdy_int = 0;
    value.tdrdy_int = 0;
    ret = mspc110_int_func_config(value);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_int_func_config failed");
        goto error;
    }

error:

    return ret;
}

static int32_t msp110_fifo_read_data(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    uint8_t data_number = 0;
    uint8_t i;
    uint8_t buf[5 * MSP110_MAX_FIFO_LEN] __attribute__((aligned(32))); /* fifo的数据格式为 P0[23:16] P0[15:8] P0[7:0] T0[15:8] T0[7:0]*/
    msp110_fifo_data_t *data_p = NULL;
    uint32_t pressure_raw = 0;
    uint16_t temp_raw = 0;
    float pressure_data = 0.0f;
    float temperature_data = 0.0f;
    int ret = 0;

    struct sensor_dat_point_t *dst_buf = NULL;

    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);
    dev->data_len = 0;

    //mspc110_dump_reg();

    data_number = mspc110_get_fifo_buf_data_number();
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter msp110_fifo_read_data,data_number = %d\n", data_number);
    if (data_number == 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (data_number >= MSP110_MAX_FIFO_LEN) {
        data_number = MSP110_MAX_FIFO_LEN;
    }
    update_sensor_dev_interval_time(dev, data_number);

    ret = mspc110_read_fifo_data(buf, data_number * 5);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_read_fifo_data failed, ret = %x", ret);
        goto error;
    }

    data_p = (msp110_fifo_data_t *)buf;

    cur_time_ns = dev->new_timestamp - data_number * dev->interval_time;

    for (i = 0; i < data_number; i++) {
        pressure_raw = data_p->press_h << 16 | data_p->press_l << 8 | data_p->press_xl;
        temp_raw = data_p->temp_h << 8 | data_p->temp_l;

        mspc110_ads1_calc(pressure_raw, temp_raw, &pressure_data, &temperature_data);
        pressure_data = pressure_data / 100.0f; /* 单位hpa */

        if (((int)pressure_data <= BARO_PRESSURE_MIN_HPA) || ((int)pressure_data >= BARO_PRESSURE_MAX_HPA)) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_read_pressure_data over range\n");
            goto error;
        }

        dst_buf->axis = SensorAxisBarometer;
        dst_buf->timestamp = cur_time_ns;
        dst_buf->x = pressure_data + get_baro_offset_value();
        dst_buf->y = temperature_data;
        dst_buf->z = barosensor_calculate_altitude(dst_buf->x); /* z定义为海拔高度值 */

        cur_time_ns += dev->interval_time;
        dst_buf++;
        dev->data_len++;
        if (dev->data_len >= MSP110_MAX_FIFO_LEN) {
            dev->data_len = 0;
        }

        data_p++;

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "mspc110 baro_start_time = %lld, pressure = %f, temperature_degc = %f\n", dst_buf->timestamp, dst_buf->x, dst_buf->y);
    }
    dev->old_timestamp = cur_time_ns;

    return IOT_ERR_SUCCESS;

error:

    return IOT_ERR_S_FAILURE;
}

static int32_t msp110_polling_read_data(SensorDevice *dev)
{
    int ret = 0;
    uint32_t pressure_raw = 0;
    uint16_t temp_raw = 0;
    float pressure_data = 0.0f;
    float temperature_data = 0.0f;
    //msp110_temperature_polarity_t polarity;
    struct sensor_dat_point_t *point = NULL;

    point = (struct sensor_dat_point_t *)(dev->data_buf);

    ret = mspc110_start_measure(SINGLE_PRESSURE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_start_measure failed, ret = %x", ret);
        goto error;
    }
    sensor_delay_ms(10); /* 128x 1.5ms 256x 2.5ms 512x 3ms 1024x 4ms，推测 2048x 5ms以上，这里延时10ms */

    ret = mspc110_read_pressure_raw_data(&pressure_raw);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_read_pressure_data failed, ret = %x", ret);
        goto error;
    }

    ret = mspc110_start_measure(SINGLE_TEMPERATURE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_start_measure failed, ret = %x", ret);
        goto error;
    }
    sensor_delay_ms(10); /* 128x 1.5ms 256x 2.5ms 512x 3ms 1024x 4ms，推测 2048x 5ms以上，这里延时10ms */

    ret = mspc110_read_temperature_raw_data(&temp_raw);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_read_temperature_data failed, ret = %x", ret);
        goto error;
    }
    mspc110_ads1_calc(pressure_raw, temp_raw, &pressure_data, &temperature_data);
    pressure_data = pressure_data / 100.0f; /* 单位hpa */

    if (((int)pressure_data <= BARO_PRESSURE_MIN_HPA) || ((int)pressure_data >= BARO_PRESSURE_MAX_HPA)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110_read_pressure_data over range\n");
        goto error;
    }

    point->timestamp = sensor_get_ms();
    point->axis = SensorAxisBarometer;
    point->x = pressure_data + get_baro_offset_value();
    point->y = temperature_data;
    point->z = barosensor_calculate_altitude(point->x); /* z定义为海拔高度值 */

    dev->data_len = 1;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "mspc110 pressure = %f, temperature_degc = %f\n", point->x, point->y);

    return IOT_ERR_SUCCESS;

error:
    return IOT_ERR_S_FAILURE;
}

static int32_t msp110_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = msp110_set_data_frequency(dev->info->odr);
            if ((dev->info->work_mode == SENSOR_FIFO_MODE) || (dev->info->work_mode == SENSOR_FIFO_POLLING)) {
                mspc110_fifo_data_mode_set(TEMPERATURE_PRESSURE);
                mspc110_start_measure(CONTINUOUS_TEMPPREATURE_PRESSURE);
            }
            //mspc110_dump_reg();
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            if ((dev->info->work_mode == SENSOR_FIFO_MODE) || (dev->info->work_mode == SENSOR_FIFO_POLLING)) {
                ret = msp110_fifo_cfg(MSP110_TRIGGER, dev->info->fifo_wm);
                if (ret) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "msp110 fifo cfg error");
                }

                ret = mspc110_fifo_data_mode_set(TEMPERATURE_PRESSURE);
                if (ret) {
                    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 set read pressure and temperature fifo data failed");
                }
            }
            //mspc110_dump_reg();
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            ret = msp110_set_power(dev, *(uint8_t *)arg);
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

static int32_t msp110_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = msp110_polling_read_data(dev);
            break;
        case SENSOR_FIFO_MODE:
            ret = msp110_fifo_read_data(dev);
            break;
        case SENSOR_FIFO_POLLING:
            ret = msp110_fifo_read_data(dev);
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

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t msp110_init(SensorDevice *dev)
{
    if (!dev) {
        goto error;
    }

    int32_t ret = 0;
    uint8_t chip_id = 0;
    uint8_t otp_data[I2C_DMA_MIN_BUF_SIZE] __attribute__((aligned(32)));
    int otp_data_size = 16;

    barosensor_power_on(1);//ldo9 set on
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "mspc110 enter!");

    /*Check device ID*/
    ret = mspc110_read_chip_id(&chip_id);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 read chip id failed! ret=0x%x", ret);
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 read chip id is 0x%x", chip_id);

    /* 对sensor进行软复位 */
    ret = mspc110_software_reset();
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "mspc110 software reset failed! ret=0x%x", ret);
        goto error;
    }

    /* 读取OTP的校准系数值 */
    ret = mspc110_read_otp_cfg_data(otp_data, otp_data_size);
    if (ret) {
        goto error;
    }

    /* 将读到的OTP的校准系数值设置到全局变量中去用于后续压力、温度的原始值转换为hpa和摄氏度 */
    mspc110_ads1_init(otp_data);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "mspc110 init Done!");

    return IOT_ERR_SUCCESS;

error:
    barosensor_power_on(0);//ldo9 set off

    return IOT_ERR_S_FAILURE;
}

static void msp110_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    msp110_sensor.new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(&msp110_sensor);
}

static const SensorOps msp110_ops = {
    .init = msp110_init,
    .io_read_data = msp110_io_read_data,
    .control = msp110_control,
};

static const SensorHardWareInfo mspc110_hw_info = {
    .i2c_dev = BARO_SENSOR_I2C_INDEX,
    .slave_addr = MSP110_I2C_SLAVE_ADDR,
    .chip_id = MSP110_ID_VALUE,
    .gpio_irq_1 = BARO_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = MSP110_MAX_FIFO_LEN,
    .pin_conf_index = 5,
};

static SensorInfo msp110_info = {
    .fifo_wm = 10,
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_FIFO_POLLING,
    .hardware_info = &mspc110_hw_info,
};

SensorDevice msp110_sensor = {
    .ops = &msp110_ops,
    .name = "mspc110",
    .tag = TAG_BAROMETER,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_BARO_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &msp110_info,
    .polling_timer = NULL,
    .polling_period = 400,/* 单位ms，SENSOR_FIFO_POLLING 模式时默认设定400，SENSOR_POLLONG_MODE模式时默认设定40 */
    .polling_timer_callback = msp110_data_handler,
};
#endif
