#include "w1160.h"
#include "als_list.h"
#include "sensor_als_api.h"

#ifdef USE_ALS_SENSOR_W1160

#define  W1160_RAW_TO_LUX_ALPHA    3.9 /* 原始值data与实测lux值转换得出 */

static int w1160_i2c_read(uint8_t reg, uint8_t *buf, uint32_t len)
{
    int ret;

    if (buf == NULL || len == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "i2c read invalid param, buf=%p len=%u",
                                                 buf, len);
        return IOT_ERR_S_FAILURE;
    }

    ret = sensor_i2c_read(w1160_als_sensor.info->hardware_info->i2c_dev, w1160_als_sensor.info->hardware_info->slave_addr,
                          reg, buf, len);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "i2c read failed, reg=0x%02x len=%u ret=%d",
                                                 reg, len, ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

static int w1160_i2c_write(uint8_t reg, uint8_t *buf, uint32_t len)
{
    int ret;

    if (buf == NULL || len == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "i2c write invalid param, buf=%p len=%u",
                                                 buf, len);
        return IOT_ERR_S_FAILURE;
    }

    ret = sensor_i2c_write(w1160_als_sensor.info->hardware_info->i2c_dev,w1160_als_sensor.info->hardware_info->slave_addr,
                           reg, buf, len);

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "i2c write failed, reg=0x%02x len=%u ret=%d",
                                                 reg, len, ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

static int w1160_soft_reset(void)
{
    int ret;
    uint8_t reg_value = 0x01;

    ret = w1160_i2c_write(W1160_REG_SOFT_RESET, &reg_value, 1);
    if (ret != IOT_ERR_S_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "soft reset failed, ret=%d", ret);
        return ret;
    }

    sensor_delay_ms(5);

    return IOT_ERR_S_SUCCESS;
}

static int w1160_update_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    int ret;
    uint8_t old_val;
    uint8_t new_val;

    if (mask == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "w1160 update bits invalid mask, reg=0x%02x mask=0x%02x",
                         reg, mask);
        return IOT_ERR_S_FAILURE;
    }


    ret = w1160_i2c_read(reg, &old_val, 1);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    new_val = (old_val & (uint8_t)(~mask)) | (val & mask);
    if (new_val == old_val) {
        return IOT_ERR_S_SUCCESS;
    }

    ret = w1160_i2c_write(reg, &new_val, 1);
    if (ret != IOT_ERR_S_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "update reg failed, reg=0x%02x old=0x%02x new=0x%02x ret=%d",
                   reg, old_val, new_val, ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

static int w1160_set_als_enable(uint8_t enable)
{
    uint8_t val;

    val = enable ? W1160_STATE_EN_ALS : 0;

    return w1160_update_bits(W1160_REG_STATE, W1160_STATE_EN_ALS, val);
}

/**
 * @brief Configure W1160 slow mode sample time and integration time.
 *
 * sample_time_slow:
 *   sample period = (sample_time_slow + 1) * 100us
 *
 * it_slow:
 *   integration time = (it_slow + 1) * 99us
 *
 * Datasheet requires SAMPLE_TIME_SLOW to be larger than IT_ALS_SLOW by 500us.
 *
 * @param sample_time_slow 15-bit sample time setting.
 * @param it_slow 12-bit integration time setting.
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int w1160_set_slow_timing(uint16_t sample_time_slow, uint16_t it_slow)
{
    uint32_t sample_us;
    uint32_t it_us;
    int ret;
    uint8_t buf[2];

    if (sample_time_slow > 0x7FFF || it_slow > 0x0FFF) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "invalid timing, sample=0x%04x it=0x%04x",
                   sample_time_slow, it_slow);
        return IOT_ERR_S_FAILURE;
    }

    /*
    * Datasheet:
    * sample period = (SAMPLE_TIME_SLOW + 1) * 100us
    * integration time = (IT_ALS_SLOW + 1) * 99us
    *
    * SAMPLE_TIME_SLOW must be larger than IT_ALS_SLOW by at least 500us.
    */
    sample_us = ((uint32_t)sample_time_slow + 1) * 100;
    it_us = ((uint32_t)it_slow + 1) * 99;

    if (sample_us < (it_us + 500)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                        "invalid timing, sample_us=%u it_us=%u",
                        (unsigned int)sample_us, (unsigned int)it_us);
        return IOT_ERR_S_FAILURE;
    }

    /* IT_ALS_SLOW[11:0]: 0x6E = [11:8], 0x6F = [7:0]. */
    buf[0] = (uint8_t)((it_slow >> 8) & 0x0F);
    buf[1] = (uint8_t)(it_slow & 0xFF);

    ret = w1160_i2c_write(W1160_REG_IT_SLOW1, buf, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "set it_slow failed, ret=%d", ret);
        return ret;
    }

    /* SAMPLE_TIME_SLOW[14:0]: 0x07 = [14:8], 0x08 = [7:0]. */
    buf[0] = (uint8_t)((sample_time_slow >> 8) & 0x7F);
    buf[1] = (uint8_t)(sample_time_slow & 0xFF);

    ret = w1160_i2c_write(W1160_REG_SAMPLE_SLOW1, buf, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"set sample_slow failed, ret=%d", ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Configure W1160 ALS data format.
 *
 * Current setting:
 *   - 16-bit DATA_ALS format
 *   - ALS saturation detection enabled
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int w1160_set_als_16bit_format(void)
{
    int ret;

    /* DATA_FORMAT_SEL=0: 16-bit data, ALS_SAT_EN=1: enable saturation check. */
    ret = w1160_update_bits(W1160_REG_ALSCTRL,
                            W1160_DATA_FORMAT_SEL | W1160_ALS_SAT_EN,
                            W1160_ALS_SAT_EN);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"set ALSCTRL failed, ret=%d", ret);
        return ret;
    }

    /* AGC_SEL_MODE must be 1. AGC_12B_MODE should be 0 when 16-bit format is selected. */
    ret = w1160_update_bits(W1160_REG_AGCCTRL2,
                            W1160_AGC_SEL_MODE | W1160_AGC_12B_MODE,
                            W1160_AGC_SEL_MODE);
    if (ret != IOT_ERR_S_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"set AGCCTRL2 failed, ret=%d", ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Set W1160 manual gain level.
 *
 * DATA_GC register uses GAIN_LEVEL[7:4].
 *
 * @param gain_level Gain level, valid range 0 ~ 15.
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int w1160_set_manual_gain(uint8_t gain_level)
{
    int ret;
    uint8_t reg_val;

    if (gain_level > W1160_MAX_GAIN_LEVEL) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "invalid gain level=%u", gain_level);

        return IOT_ERR_S_FAILURE;
    }

    /* Manual gain mode requires auto gain disabled. */
    ret = w1160_update_bits(W1160_REG_AGCCTRL1, W1160_EN_ALS_AUTO_GAIN, 0);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "disable auto gain failed, ret=%d", ret);
        return ret;
    }

    ret = w1160_update_bits(W1160_REG_MANUAL_GAIN_CTRL,
                            W1160_MANUAL_GAIN_MODE,
                            W1160_MANUAL_GAIN_MODE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "enable manual gain failed, ret=%d", ret);
        return ret;
    }

    reg_val = (uint8_t)((gain_level << W1160_GAIN_LEVEL_SHIFT) & W1160_GAIN_LEVEL_MASK);

    ret = w1160_update_bits(W1160_REG_DATA_GC,
                            W1160_GAIN_LEVEL_MASK,
                            reg_val);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"set gain failed, gain=%u ret=%d", gain_level, ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Enable W1160 auto gain mode.
 *
 * @param dev Pointer to W1160 device object.
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int w1160_set_auto_gain(void)
{
    int ret;

    ret = w1160_update_bits(W1160_REG_MANUAL_GAIN_CTRL, W1160_MANUAL_GAIN_MODE, 0);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    ret = w1160_update_bits(W1160_REG_AGCCTRL1,
                            W1160_EN_ALS_AUTO_GAIN,
                            W1160_EN_ALS_AUTO_GAIN);
    if (ret) {
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Configure W1160 slow power mode and flicker reduction switch.
 * flicker reduction:降低环境光中交流灯光闪烁对 ALS 采样结果的影响，让光感输出更稳定。
 * @param enable_flicker_reduction 0: disable, non-zero: enable.
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int w1160_set_slow_power_mode(uint8_t enable_flicker_reduction)
{
    uint8_t val = 0;

    if (enable_flicker_reduction) {
        val |= W1160_POWER_EN_FLK_REDUCTION;
    }

    /* ALS_POWER_MODE=0: slow mode. */
    return w1160_update_bits(W1160_REG_POWER_MODE,
                             W1160_POWER_ALS_POWER_MODE | W1160_POWER_EN_FLK_REDUCTION,
                             val);
}

/**
 * @brief Configure W1160 basic ALS mode.
 *
 * Current configuration:
 *   - Slow mode
 *   - Flicker reduction disabled
 *   - 16-bit ALS data format
 *   - ALS saturation detection enabled
 *   - Manual gain LV9
 *   - SAMPLE_TIME_SLOW = 0x12BF, about 480ms
 *   - IT_ALS_SLOW = 0x00A9, about 16.830ms
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int w1160_config_als_default(void)
{
    int ret;
    uint8_t reg_value = 0;

    /* Disable ALS before changing timing/gain registers. */
    ret = w1160_set_als_enable(0);
    if (ret) {
        return ret;
    }

    ret = w1160_set_slow_power_mode(0);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"set power mode failed, ret=%d", ret);
        return ret;
    }

    ret = w1160_set_als_16bit_format();
    if (ret) {
        return ret;
    }

    /* Internal analog frontend calibration threshold recommended by datasheet. */
    reg_value = 0x0A;
    ret = w1160_i2c_write(W1160_REG_THD_SAT_GC, &reg_value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"set THD_SAT_GC failed, ret=%d", ret);
        return ret;
    }

    ret = w1160_set_slow_timing(W1160_DEFAULT_SAMPLE_SLOW,
                                W1160_DEFAULT_IT_SLOW);
    if (ret) {
        return ret;
    }

    ret = w1160_set_manual_gain(W1160_DEFAULT_GAIN_LEVEL);
    if (ret) {
        return ret;
    }

    ret = w1160_set_als_enable(1);
    if (ret != IOT_ERR_S_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"enable ALS failed, ret=%d", ret);
        return ret;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Convert W1160 raw data to lux_x100.
 *
 * This conversion is only an approximate formula for the default configuration:
 *   GAIN_LEVEL = LV9
 *   SAMPLE_TIME_SLOW = 0x12BF
 *   IT_ALS_SLOW = 0x00A9
 *
 * Datasheet gives ALS sensitivity as 2330 counts at 100 lux under this condition.
 * Therefore:
 *   lux = raw * 100 / 2330
 *
 * For production, replace this with a calibrated formula.
 */
static uint32_t w1160_raw_to_lux_x100(uint16_t raw)
{
    return (uint32_t)raw * W1160_RAW_TO_LUX_ALPHA;
}

/**
 * @brief Poll and read one ALS sample from W1160.
 *
 * This function polls FLAG1.FLG_ALS_DR. When data is ready, it reads DATA1_ALS
 * and DATA2_ALS by sequential read.
 *
 * @param data Output ALS data.
 * @param timeout_ms Timeout in milliseconds.
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
int w1160_read_als_data(w1160_als_data_t *data, uint32_t timeout_ms)
{
    int ret;
    uint8_t flag = 0;
    uint8_t buf[2] = {0};
    uint8_t gain = 0;
    uint32_t elapsed_ms = 0;

    if (data == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    while (elapsed_ms < timeout_ms) {
        ret = w1160_i2c_read(W1160_REG_FLAG1, &flag, 1);
        if (ret) {
            return ret;
        }

        if ((flag & W1160_FLAG_ALS_DR) != 0) {
            break;
        }

        sensor_delay_ms(W1160_POLL_DELAY_MS);
        elapsed_ms += W1160_POLL_DELAY_MS;
    }

    if ((flag & W1160_FLAG_ALS_DR) == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"read ALS timeout, flag=0x%02x timeout=%u",
                   flag, (unsigned int)timeout_ms);
        return IOT_ERR_S_FAILURE;
    }

    /*
     * Sequential read:
     *   0x13 = DATA_ALS[15:8]
     *   0x14 = DATA_ALS[7:0]
     * Reading DATA_ALS[15:0] clears FLG_ALS_DR automatically.
     */
    ret = w1160_i2c_read(W1160_REG_DATA1_ALS, buf, 2);
    if (ret) {
        return ret;
    }

    ret = w1160_i2c_read(W1160_REG_DATA_GC, &gain, 1);
    if (ret) {
        return ret;
    }

    data->raw = ((uint16_t)buf[0] << 8) | buf[1];
    data->gain_level = (gain & W1160_GAIN_LEVEL_MASK) >> W1160_GAIN_LEVEL_SHIFT;
    data->saturated = ((flag & W1160_FLAG_ALS_SAT) != 0) ? 1 : 0;

    /* ALS 光感已经饱和了，当前这次 raw 数据不可靠 */
    if (data->saturated) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"ALS saturated, raw=%u gain=%u flag=0x%02x",
                   data->raw, data->gain_level, flag);
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"ALS raw=%u gain=%u", data->raw, data->gain_level);

    return IOT_ERR_S_SUCCESS;
}

static int w1160_check_chip_id(void)
{
    int ret;
    uint8_t id = 0;

    ret = w1160_i2c_read(W1160_REG_PDT_ID, &id, 1);
    if (ret != IOT_ERR_S_SUCCESS) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "read product id failed, ret=%d", ret);
        return ret;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "product id=0x%02x", id);

    if (id != W1160_PRODUCT_ID) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "invalid product id, expect=0x%02x actual=0x%02x",
                   W1160_PRODUCT_ID, id);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

static int32_t w1160_open(uint8_t enable)
{
    int ret;

    if (enable) {

        als_sensor_power_on(1);

        sensor_delay_ms(50);

        ret = w1160_soft_reset();
        if (ret) {
            goto error;
        }

        sensor_delay_ms(5);

        ret = w1160_config_als_default();
        if (ret) {
            goto error;
        }
    }
    else {
        ret = w1160_set_als_enable(0);
        if (ret) {
            goto error;
        }

       als_sensor_power_on(0);
    }

    return IOT_ERR_S_SUCCESS;

error:
    als_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t w1160_init(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    als_sensor_power_on(1);

    sensor_delay_ms(50); /* power上电至少需要延时35ms 再去读i2c。这里延时50ms */

    ret = w1160_check_chip_id();

    if (ret) {
        als_sensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;

}

static int32_t w1160_io_read_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    w1160_als_data_t data;

    struct sensor_dat_point_t *point = (struct sensor_dat_point_t *)(dev->data_buf);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);
    ret = w1160_read_als_data(&data, W1160_ALS_READ_TIMEOUT_MS);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get data failed", __func__);

        return IOT_ERR_S_FAILURE;
    }

    point->ix = w1160_raw_to_lux_x100(data.raw);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "w1160 lux = %d\n", point->ix);

    /* 若sensor reset失败，且读到的光感数据为0.则使用默认光感值对应level 6等级亮度，不影响用户使用 */
    if (dev->state & SENSOR_FAIL) {
        if (point->ix == 0) {
            point->ix = LIGHT_DEFAULT_VALUE;
        }
        else {
            dev->state &= ~SENSOR_FAIL;
        }
    }

    point->timestamp = sensor_get_ms();
    dev->data_len = 1;

    return IOT_ERR_SUCCESS;
}

static int32_t w1160_control(SensorDevice *dev, int cmd, void *arg)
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
                ret = w1160_open(1);
            }
            else {
                ret = w1160_open(0);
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

static void w1160_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    sensor_irq_cb_set_flag(&w1160_als_sensor);
}

static const SensorOps w1160_ops = {
    .init = w1160_init,
    .io_read_data = w1160_io_read_data,
    .control = w1160_control,
};

static const SensorHardWareInfo w1160_hw_info = {
    .i2c_dev = ALS_SENSOR_I2C_INDEX,
    .slave_addr = W1160_I2C_ADDR,
    .pin_conf_index = 4,
    .gpio_irq_1 = ALS_SNESOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 10,
    .chip_id = 0,
};

static SensorInfo w1160_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 10,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &w1160_hw_info,
};

SensorDevice w1160_als_sensor = {
    .ops = &w1160_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_ALS,
    .name = "w1160",
    .irq_cb_flag = SENSOR_ALS_SENSOR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &w1160_info,
    .polling_timer = NULL,
    .polling_period = ALS_TIMER_PERIOD,
    .polling_timer_callback = w1160_data_handler,
};
#endif

