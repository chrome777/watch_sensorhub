#include "stk71263.h"
#include "barometric_sensor_list.h"

#ifdef USE_BARO_SENSOR_STK71263

/****************************************************************************
 * Private Functions Declare
 ****************************************************************************/
static int _stk71263_set_mode(stk71263_mode_t mode);
static int stk71263_fifo_config(stk71263_fifo_mode_t mode, uint8_t press_en, uint8_t temp_en, uint8_t temp_first);
static int stk71263_fifo_set_watermark(uint16_t wm_bytes);
static int stk71263_fifo_enable_watermark_irq(uint8_t enable, uint8_t int_active_high, uint8_t int_open_drain);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/**
 * @brief Read single register value from STK71263
 *
 * @param reg Register address
 * @param val Output register value buffer
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_read_reg(uint8_t reg, uint8_t *val)
{
    if (!val) {
        return IOT_ERR_S_FAILURE;
    }

    return sensor_i2c_read(stk71263_sensor.info->hardware_info->i2c_dev, stk71263_sensor.info->hardware_info->slave_addr, reg, val, 1);
}

/**
 * @brief Write single register value from STK71263
 *
 * @param reg Register address
 * @param val Output register value buffer
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_write_reg(uint8_t reg, uint8_t val)
{
    return sensor_i2c_write(stk71263_sensor.info->hardware_info->i2c_dev, stk71263_sensor.info->hardware_info->slave_addr, reg, &val, 1);
}

/**
 * @brief Burst read multiple bytes from STK71263
 *
 * This interface is mainly used for:
 *  - FIFO burst read
 *  - continuous register read
 *  - pressure/temperature bulk read
 *
 * @param reg Start register address
 * @param buf Output data buffer
 * @param len Read length in bytes
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_port_i2c_read(uint8_t reg, uint8_t *buf, uint32_t len)
{
    if (!buf) {
        return IOT_ERR_S_FAILURE;
    }

    return sensor_i2c_read(stk71263_sensor.info->hardware_info->i2c_dev, stk71263_sensor.info->hardware_info->slave_addr, reg, buf, len);
}

/**
 * @brief Update specific bits of STK71263 register
 *
 * Read register first, then update only the bits specified by mask.
 *
 * @param reg  Register address
 * @param mask Bit mask to update
 * @param val  New bit value, only bits in mask are valid
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - others            : failed
 */
static int stk71263_update_bits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t old_val;
    uint8_t new_val;
    int ret;

    ret = stk71263_read_reg(reg, &old_val);
    if (ret != 0) {
        return ret;
    }

    new_val = (old_val & ~mask) | (val & mask);

    if (new_val == old_val) {
        return IOT_ERR_S_SUCCESS;
    }

    return stk71263_write_reg(reg, new_val);
}

/**
 * @brief Convert signed 24-bit raw data to signed 32-bit data
 *
 * STK71263 temperature data is 24-bit two's complement.
 *
 * @param raw 24-bit raw data
 *
 * @return signed 32-bit value
 */
static int32_t stk71263_s24_to_s32(uint32_t raw)
{
    if (raw & 0x800000u) {
        raw |= 0xFF000000u;
    }

    return (int32_t)raw;
}

/**
 * @brief Convert 3 bytes in XLSB-first order to unsigned 24-bit data
 *
 * Byte order:
 * buf[0] = XLSB
 * buf[1] = LSB
 * buf[2] = MSB
 *
 * @param buf Input 3-byte buffer
 *
 * @return unsigned 24-bit value
 */
static uint32_t stk71263_get_u24_xlsb_first(const uint8_t *buf)
{
    return ((uint32_t)buf[2] << 16) | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[0]);
}

/**
 * @brief Perform software reset for STK71263
 *
 * Write reset command to RESET register, then wait sensor
 * internal reset sequence complete.
 *
 * RESET register : 0x7E
 * RESET command  : 0xB6
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - others            : failed
 */
static int stk71263_soft_reset(void)
{
    int ret;

    ret = stk71263_write_reg(STK71263_REG_RESET, STK71263_RESET_CMD);
    if (ret) {
        return ret;
    }

    sensor_delay_ms(5);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Perform software reset for STK71263
 *
 * Write reset command to RESET register, then wait sensor
 * internal reset sequence complete.
 *
 * RESET register : 0x7E
 * RESET command  : 0xB6
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - others            : failed
 */
static int stk71263_set_power(SensorDevice *dev, uint8_t on)
{
    (void)dev;
    int ret = IOT_ERR_SUCCESS;

    if (on) {
        barosensor_power_on(1);
        ret = stk71263_soft_reset();
        if (ret != 0) {
            goto error;
        }
        /*
         * datasheet 建议修改配置前先进入 sleep mode。
         */
        ret = _stk71263_set_mode(STK71263_MODE_SLEEP);
        if (ret) {
            goto error;
        }
        sensor_delay_ms(2);
        /*
         * 推荐配置：
         * Handheld 标准精度：OSR_P=x16, OSR_T=x4, IIR=3, ODR=10Hz。
         * datasheet use case 里给了类似推荐。
         */
        ret = stk71263_write_reg(STK71263_REG_OSR,
                                 ((uint8_t)STK71263_OSR_X4 << 4) |
                                 ((uint8_t)STK71263_OSR_X16));
        if (ret) {
            goto error;
        }

        ret = stk71263_write_reg(STK71263_REG_ODR, STK71263_ODR_10HZ);
        if (ret ) {
            goto error;
        }
        /*
         * FILTER:
         * [6:4] IIR_COEF_T
         * [2:0] IIR_COEF_P
         */
        ret = stk71263_write_reg(STK71263_REG_FILTER, (3u << 4) | 3u);
        if (ret) {
            goto error;
        }

        ret = _stk71263_set_mode(STK71263_MODE_NORMAL);
        if (ret) {
            goto error;
        }
    }
    else {
        ret = stk71263_write_reg(STK71263_REG_PWR_CTRL, 0x00);
        barosensor_power_on(0);
        dev->old_timestamp = 0;
    }

    return ret;

error:
    barosensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief 设置 sensor 工作模式
 *
 * @param mode
 *  - STK71263_MODE_SLEEP
 *  - STK71263_MODE_FORCE
 *  - STK71263_MODE_NORMAL
 *
 * @return
 *  - IOT_ERR_S_FAILURE  : success
 *  - IOT_ERR_S_SUCCESS  : failed
 */
static int _stk71263_set_mode(stk71263_mode_t mode)
{
    uint8_t val;

    val = STK71263_PWR_PRESS_EN |
          STK71263_PWR_TEMP_EN |
          ((uint8_t)mode << STK71263_PWR_MODE_SHIFT);

    return stk71263_write_reg(STK71263_REG_PWR_CTRL, val);
}

/**
 * @brief Set STK71263 output data rate (ODR)
 *
 * Configure sensor sampling frequency through ODR register.
 *
 * Datasheet recommends entering sleep mode before
 * changing ODR configuration.
 *
 * Supported ODR examples:
 *  - STK71263_ODR_25HZ
 *  - STK71263_ODR_10HZ
 *  - STK71263_ODR_1HZ
 *  - STK71263_ODR_0_5HZ
 *
 * @param odr Output data rate configuration
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int _stk71263_set_odr(stk71263_odr_t odr)
{
    int ret = IOT_ERR_S_SUCCESS;

    if ((uint8_t)odr > 0x1F) {
        return IOT_ERR_S_FAILURE;
    }

    /* 修改配置前先进入 sleep */
    ret = _stk71263_set_mode(STK71263_MODE_SLEEP);
    if (ret) {
        return ret;
    }

    sensor_delay_ms(2);

    /* ODR register = 0x1D, bit[4:0] = ODR_SEL */
    ret = stk71263_write_reg(STK71263_REG_ODR, ((uint8_t)odr & 0x1F));
    if (ret) {
        return ret;
    }

    /* 配置完成后恢复 normal mode */
    return _stk71263_set_mode(STK71263_MODE_NORMAL);
}

/**
 * @brief Set STK71263 output data rate (ODR)
 *
 * Configure sensor sampling frequency through _stk71263_set_odr function.
 *
 * Datasheet recommends entering sleep mode before
 * changing ODR configuration.
 *
 * Supported ODR examples:
 *  - SENSOR_SAMPLING_FREQUENCY_10HZ
 *  - SENSOR_SAMPLING_FREQUENCY_15HZ
 *  - SENSOR_SAMPLING_FREQUENCY_25HZ
 *  - SENSOR_SAMPLING_FREQUENCY_50HZ
 *
 * @param odr Output data rate configuration
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int32_t stk71263_set_odr(uint8_t odr)
{
    int32_t ret;

    switch (odr) {
        case SENSOR_SAMPLING_FREQUENCY_10HZ:
            ret = _stk71263_set_odr(STK71263_ODR_10HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_15HZ:
            ret = _stk71263_set_odr(STK71263_ODR_25HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            ret = _stk71263_set_odr(STK71263_ODR_25HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            ret = _stk71263_set_odr(STK71263_ODR_50HZ);
            break;
        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            ret = _stk71263_set_odr(STK71263_ODR_100HZ);
            break;
        default:
            ret = _stk71263_set_odr(STK71263_ODR_25HZ);
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "stk71263 set data frequency error,frequency = %d", odr);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

/**
 * @brief Check STK71263 chip ID
 *
 * Read CHIP_ID register and verify whether the sensor
 * matches expected STK71263 device ID.
 *
 * This interface is usually called during sensor initialization
 * to confirm I2C communication and device identity.
 *
 * Expected chip ID:
 *  - STK71263_CHIP_ID_VALUE (0xA4)
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : chip id matched
 *  - IOT_ERR_S_FAILURE : chip id mismatch or i2c read failed
 */
static int32_t stk71263_check_chip_id(void)
{
    uint8_t chip_id;
    int ret;

    ret = stk71263_read_reg(STK71263_REG_CHIP_ID, &chip_id);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (chip_id != STK71263_CHIP_ID_VALUE) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Read pressure and temperature data from STK71263
 *
 * Read raw pressure and temperature registers, then convert
 * raw ADC data to engineering values.
 *
 * Output unit:
 *  - pressure    : Pa x100
 *  - temperature : °C x100
 *
 * Example:
 *  - pressure_pa    100325.12 Pa
 *  - temperature_c  25.34 °C
 *
 * This interface is mainly used in:
 *  - polling mode
 *  - force mode
 *
 * FIFO mode should use:
 *  - stk71263_fifo_read_frames()
 *
 * @param data Output pressure and temperature data
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_read_data(stk71263_data_t *data)
{
    uint8_t buf[6];
    uint32_t press_raw;
    uint32_t temp_raw_u;
    int32_t temp_raw;
    int ret;

    if (data == 0) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * PRESS_XLSB(0x04) ~ TEMP_MSB(0x09)，连续读 6 字节。
     * 压力 raw / 32 = Pa
     * 温度 raw / 4096 = °C
     */
    ret = stk71263_port_i2c_read(STK71263_REG_PRESS_XLSB, buf, sizeof(buf));
    if (ret != 0) {
        return ret;
    }

    press_raw = stk71263_get_u24_xlsb_first(&buf[0]);
    temp_raw_u = stk71263_get_u24_xlsb_first(&buf[3]);
    temp_raw = stk71263_s24_to_s32(temp_raw_u);

    data->pressure_pa = press_raw / 32u;
    data->temperature_c = temp_raw / 4096;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Perform one-shot measurement in force mode
 *
 * Configure sensor to force mode, wait measurement complete,
 * then read pressure and temperature data.
 *
 * In force mode:
 *  - sensor performs only one measurement
 *  - sensor automatically returns to sleep mode after conversion
 *  - suitable for ultra low power applications
 *
 * This interface waits until pressure and temperature data
 * become ready or timeout occurs.
 *
 * Typical use cases:
 *  - low power standby measurement
 *  - weather monitoring
 *  - periodic barometer sampling
 *
 * Output unit:
 *  - pressure    : Pa
 *  - temperature : °C
 *
 * @param data Output pressure and temperature data
 * @param timeout_ms Measurement timeout in milliseconds
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_read_force(stk71263_data_t *data, uint32_t timeout_ms)
{
    uint8_t status;
    int ret = IOT_ERR_S_SUCCESS;

    if (data == 0) {
        return IOT_ERR_S_FAILURE;
    }

    ret = _stk71263_set_mode(STK71263_MODE_FORCE);
    if (ret != 0) {
        return ret;
    }

    while (timeout_ms--) {
        ret = stk71263_read_reg(STK71263_REG_STATUS, &status);
        if (ret != 0) {
            return ret;
        }

        if ((status & STK71263_STATUS_DRDY_PRESS) &&
            (status & STK71263_STATUS_DRDY_TEMP)) {
            return stk71263_read_data(data);
        }

        sensor_delay_ms(1);
    }

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Configure STK71263 FIFO working mode
 *
 * Configure FIFO enable state, FIFO mode, pressure/temperature
 * data storage and FIFO data order.
 *
 * Datasheet recommends entering sleep mode before changing
 * FIFO / OSR / ODR / FILTER related configurations.
 *
 * Supported FIFO modes:
 *  - STK71263_FIFO_BYPASS
 *      FIFO disabled
 *
 *  - STK71263_FIFO_STREAM
 *      FIFO stream mode
 *      oldest data overwritten when FIFO full
 *
 *  - STK71263_FIFO_FIFO
 *      FIFO stop-on-full mode
 *      sampling stops when FIFO full
 *
 * FIFO frame format:
 *
 * temp_first = 1:
 *  TEMP_XLSB
 *  TEMP_LSB
 *  TEMP_MSB
 *  PRESS_XLSB
 *  PRESS_LSB
 *  PRESS_MSB
 *
 * temp_first = 0:
 *  PRESS_XLSB
 *  PRESS_LSB
 *  PRESS_MSB
 *  TEMP_XLSB
 *  TEMP_LSB
 *  TEMP_MSB
 *
 * @param mode FIFO working mode
 * @param press_en Enable pressure data storage in FIFO
 * @param temp_en Enable temperature data storage in FIFO
 * @param temp_first FIFO data order selection
 *                   1: temperature data first
 *                   0: pressure data first
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_fifo_config(stk71263_fifo_mode_t mode, uint8_t press_en, uint8_t temp_en, uint8_t temp_first)
{
    int ret = 0;
    uint8_t cfg = 0;
    /*
     * 修改 FIFO/OSR/ODR/FILTER 这类配置前，建议先 sleep。
     */
    ret = _stk71263_set_mode(STK71263_MODE_SLEEP);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }
    sensor_delay_ms(2);

    if (mode == STK71263_FIFO_BYPASS) {
        cfg = 0;
    } else {
        cfg |= STK71263_FIFO_EN;

        if (mode == STK71263_FIFO_FIFO) {
            cfg |= STK71263_FIFO_MODE;
        }

        if (press_en) {
            cfg |= STK71263_FIFO_PRESS_EN;
        }

        if (temp_en) {
            cfg |= STK71263_FIFO_TEMP_EN;
        }

        /*
         * FIFO_DATA_ORDER = 1:
         * TEMP_XLSB, TEMP_LSB, TEMP_MSB,
         * PRESS_XLSB, PRESS_LSB, PRESS_MSB
         */
        if (temp_first) {
            cfg |= STK71263_FIFO_DATA_ORDER;
        }
    }

    return stk71263_write_reg(STK71263_REG_FIFO_CFG_0, cfg);
}

/**
 * @brief Set STK71263 FIFO watermark threshold
 *
 * Configure FIFO watermark level in bytes. When FIFO valid data
 * bytes reach this threshold, FIFO watermark interrupt can be
 * triggered if watermark interrupt is enabled.
 *
 * FIFO watermark is a 10-bit value:
 *  - FIFO_WM_0[7:0]
 *  - FIFO_WM_1[1:0]
 *
 * Valid range:
 *  - 1 ~ STK71263_FIFO_MAX_BYTES
 *
 * @param wm_bytes FIFO watermark threshold in bytes
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_fifo_set_watermark(uint16_t wm_bytes)
{
    uint8_t val;
    int ret;

    if ((wm_bytes > STK71263_FIFO_MAX_BYTES) || (wm_bytes == 0)) {
        wm_bytes = STK71263_FIFO_MAX_BYTES;
    }

    val = wm_bytes & 0xFF;
    ret = stk71263_write_reg(STK71263_REG_FIFO_WM_0, val);
    if (ret != 0) {
        return ret;
    }

    val = (wm_bytes >> 8) & 0x03;
    return stk71263_write_reg(STK71263_REG_FIFO_WM_1, val);
}

/**
 * @brief Configure FIFO watermark interrupt
 *
 * Enable or disable FIFO watermark interrupt and configure
 * interrupt pin electrical characteristics.
 *
 * Interrupt is triggered when FIFO valid data bytes reach
 * configured watermark threshold.
 *
 * INT pin configuration:
 *  - interrupt polarity
 *  - push-pull / open-drain mode
 *
 * @param enable
 *  - 1: enable FIFO watermark interrupt
 *  - 0: disable FIFO watermark interrupt
 *
 * @param int_active_high
 *  - 1: interrupt active high
 *  - 0: interrupt active low
 *
 * @param int_open_drain
 *  - 1: open-drain output
 *  - 0: push-pull output
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_fifo_enable_watermark_irq(uint8_t enable, uint8_t int_active_high, uint8_t int_open_drain)
{
    uint8_t mask;
    uint8_t val;

    /*
     * FWTM_EN : FIFO watermark interrupt enable
     * INT_LV  : interrupt polarity
     * INT_OD  : open-drain enable
     */
    mask = STK71263_FWTM_EN |
           STK71263_INT_LV |
           STK71263_INT_OD;

    val = 0;

    /*
     * Enable FIFO watermark interrupt
     */
    if (enable) {
        val |= STK71263_FWTM_EN;
    }

    /*
     * Configure interrupt polarity
     */
    if (int_active_high) {
        val |= STK71263_INT_LV;
    }

    /*
     * Configure INT output mode
     */
    if (int_open_drain) {
        val |= STK71263_INT_OD;
    }

    return stk71263_update_bits(STK71263_REG_INT_CTRL_0,
                                mask,
                                val);
}

/**
 * @brief Set STK71263 sensor work mode
 *
 * This interface is used to switch sensor operating mode:
 *  - polling mode
 *  - FIFO watermark interrupt mode
 *
 * In polling mode:
 *  - FIFO is disabled
 *  - interrupt is disabled
 *  - application reads pressure data periodically
 *
 * In FIFO watermark interrupt mode:
 *  - FIFO stream mode is enabled
 *  - FIFO watermark interrupt is enabled
 *  - sensor data is buffered internally
 *  - MCU is woken up by watermark interrupt
 *
 * Datasheet recommends entering sleep mode before
 * changing FIFO / ODR / FILTER related configurations.
 *
 * @param dev Sensor device instance
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_set_work_mode(SensorDevice *dev)
{
    int ret;
    uint16_t wm_bytes;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * datasheet建议：
     * 修改FIFO/ODR配置前先进入sleep mode
     */
    ret = _stk71263_set_mode(STK71263_MODE_SLEEP);
    if (ret) {
        return ret;
    }

    sensor_delay_ms(2);
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            /*
             * 关闭FIFO
             */
            ret = stk71263_write_reg(STK71263_REG_FIFO_CFG_0, 0x00);
            if (ret) {
                goto error;
            }
            /*
             * 关闭所有FIFO中断
             */
            ret = stk71263_update_bits(STK71263_REG_INT_CTRL_0, STK71263_FWTM_EN | STK71263_FFULL_EN, 0x00);
            if (ret) {
                goto error;
            }
            ret = _stk71263_set_mode(STK71263_MODE_NORMAL);
            if (ret) {
                goto error;
            }
            break;
        case SENSOR_FIFO_MODE:
            /*
             * stream mode
             * pressure + temperature
             * temp first
             */
            ret = stk71263_fifo_config(STK71263_FIFO_STREAM, 1, 1, 1);
            if (ret) {
                goto error;
            }
            /*
             * pressure + temp:
             * 1 frame = 6 bytes
             */
            wm_bytes = dev->info->fifo_wm * STK71263_FIFO_FRAME_PT;
            if (wm_bytes > STK71263_FIFO_MAX_BYTES) {
                wm_bytes = STK71263_FIFO_MAX_BYTES;
            }

            /*
             * 设置watermark
             */
            ret = stk71263_fifo_set_watermark(wm_bytes);
            if (ret) {
                goto error;
            }
            /*
             * 使能watermark interrupt
             * active high
             * push-pull
             */
            ret = stk71263_fifo_enable_watermark_irq(1, 1, 0);
            if (ret) {
                goto error;
            }

            ret = _stk71263_set_mode(STK71263_MODE_NORMAL);
            if (ret) {
                goto error;
            }
            break;
        default:
            break;
    }

    return IOT_ERR_S_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Get STK71263 FIFO valid byte count
 *
 * Read FIFO_LENGTH_0 and FIFO_LENGTH_1 registers to get
 * current valid data bytes in FIFO.
 *
 * FIFO byte count is 10-bit:
 *  - FIFO_LENGTH_0[7:0]
 *  - FIFO_LENGTH_1[1:0]
 *
 * @param len Output FIFO valid byte count
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_fifo_get_len(uint16_t *len)
{
    uint8_t buf[2];
    int ret;

    if (len == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    ret = stk71263_port_i2c_read(STK71263_REG_FIFO_LEN_0,
                                 buf,
                                 sizeof(buf));
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    *len = (uint16_t)buf[0] |
           (((uint16_t)buf[1] & 0x03u) << 8);

    if (*len > STK71263_FIFO_MAX_BYTES) {
        *len = STK71263_FIFO_MAX_BYTES;
    }

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Parse one pressure + temperature FIFO frame
 *
 * This function parses one FIFO frame and converts raw data
 * to engineering values.
 *
 * Current frame format assumes FIFO_DATA_ORDER = 1:
 *  - Byte0: TEMP_XLSB
 *  - Byte1: TEMP_LSB
 *  - Byte2: TEMP_MSB
 *  - Byte3: PRESS_XLSB
 *  - Byte4: PRESS_LSB
 *  - Byte5: PRESS_MSB
 *
 * Conversion:
 *  - pressure    = raw / 32 Pa
 *  - temperature = signed_raw / 4096 °C
 *
 * Output unit:
 *  - pressure_pa    : Pa
 *  - temperature_c  : °C
 *
 * @param frame Input FIFO frame buffer, at least 6 bytes
 * @param data Output parsed pressure and temperature data
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : invalid parameter
 */
static int stk71263_fifo_parse_pt_frame(const uint8_t *frame, stk71263_data_t *data)
{
    uint32_t temp_raw_u;
    uint32_t press_raw;
    int32_t temp_raw;

    if (frame == 0 || data == 0) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * 当前驱动默认 FIFO_DATA_ORDER = 1:
     * Byte0 TEMP_XLSB
     * Byte1 TEMP_LSB
     * Byte2 TEMP_MSB
     * Byte3 PRESS_XLSB
     * Byte4 PRESS_LSB
     * Byte5 PRESS_MSB
     */
    temp_raw_u = stk71263_get_u24_xlsb_first(&frame[0]);
    press_raw  = stk71263_get_u24_xlsb_first(&frame[3]);

    temp_raw = stk71263_s24_to_s32(temp_raw_u);

    data->pressure_pa = press_raw / 32u;
    data->temperature_c = temp_raw / 4096;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Read one STK71263 sample in polling mode
 *
 * In polling mode, this function triggers one force-mode
 * measurement, reads pressure and temperature data, then fills
 * one sensor data point into dev->data_buf.
 *
 * Data flow:
 *  - trigger force mode measurement
 *  - read pressure / temperature
 *  - apply barometer pressure offset
 *  - calculate altitude from pressure
 *  - report one data frame
 *
 * @param dev Sensor device instance
 *
 * @return
 *  - IOT_ERR_S_SUCCESS : success
 *  - IOT_ERR_S_FAILURE : failed
 */
static int stk71263_polling_read_frames(SensorDevice *dev)
{
    int ret;
    stk71263_data_t data;
    struct sensor_dat_point_t *dst_buf = NULL;

    if (dev == NULL || dev->data_buf == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    dst_buf = (struct sensor_dat_point_t *)dev->data_buf;
    dev->data_len = 0;

    ret = stk71263_read_force(&data, STK71263_FORCE_TIMEOUT_MS);
    if (ret != IOT_ERR_S_SUCCESS) {
        return ret;
    }

    dst_buf->axis = SensorAxisBarometer;
    dst_buf->timestamp = sensor_get_ms();
    dst_buf->x = data.pressure_pa / 100 + get_baro_offset_value(); /* hpa */
    dst_buf->y = data.temperature_c;
    dst_buf->z = barosensor_calculate_altitude(dst_buf->x);

    /*
     * Only one sample is generated in polling mode.
     */
    dev->data_len = 1;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Read STK71263 FIFO frames and convert them to sensor data points.
 *
 * 读取流程：
 * 1. 读取 FIFO 当前有效字节数
 * 2. 按完整 frame 对齐，避免 partial frame read
 * 3. 从 FIFO_DATA(0x14) burst read 数据
 * 4. 逐帧解析 pressure/temp
 * 5. 填充到 dev->data_buf，并更新 timestamp。
 *
 * @param dev Sensor device pointer.
 *
 * @return IOT_ERR_S_SUCCESS on success, otherwise error code.
 */
static int stk71263_fifo_read_frames(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    uint16_t frame_count;
    uint16_t i;
    int ret;
    struct sensor_dat_point_t *dst_buf = NULL;
    stk71263_data_t out_data[STK71263_MAX_FIFO_LEN];
    uint16_t fifo_len;

    if (dev == NULL || dev->data_buf == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    dst_buf = (struct sensor_dat_point_t *)dev->data_buf;
    dev->data_len = 0;

    ret = stk71263_fifo_get_len(&fifo_len);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * 如果同时打开 pressure + temp，必须按 6 字节 frame 对齐读。
     * 防止 partial frame read。
     */
    fifo_len = (fifo_len / STK71263_FIFO_FRAME_PT) * STK71263_FIFO_FRAME_PT;

    if (fifo_len == 0) {
        return IOT_ERR_S_FAILURE;
    }

    int size = round_up(fifo_len, __DMA_ALIGNED_LINE_SIZE);
    uint8_t buf[size] __attribute__((aligned(32)));

    /*
     * 从 FIFO_DATA(0x14) 开始 burst read。
     * Datasheet 建议 FIFO 使用 burst read。
     */
    ret = stk71263_port_i2c_read(STK71263_REG_FIFO_DATA, buf, fifo_len);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    frame_count = fifo_len / STK71263_FIFO_FRAME_PT;
    if (frame_count == 0) {
        return IOT_ERR_S_FAILURE;
    }

    if (frame_count > STK71263_MAX_FIFO_LEN) {
        frame_count = STK71263_MAX_FIFO_LEN;
    }

    update_sensor_dev_interval_time(dev, frame_count);
    cur_time_ns = dev->new_timestamp - frame_count * dev->interval_time;

    for (i = 0; i < frame_count; i++) {
        ret = stk71263_fifo_parse_pt_frame(&buf[i * STK71263_FIFO_FRAME_PT],
                                           &out_data[i]);
        if (ret) {
            dev->data_len = 0;
            return ret;
        }

        dst_buf->axis = SensorAxisBarometer;
        dst_buf->timestamp = cur_time_ns;
        dst_buf->x = out_data[i].pressure_pa / 100 + get_baro_offset_value(); /* hpa */
        dst_buf->y = out_data[i].temperature_c;
        dst_buf->z = barosensor_calculate_altitude(dst_buf->x);

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
            "FIFO[%02u] ts=%llu pressure=%f temp=%f altitude=%f\n",
            i,
            cur_time_ns,
            dst_buf->x,
            dst_buf->y,
            dst_buf->z);

        cur_time_ns += dev->interval_time;
        dst_buf++;
        dev->data_len++;
    }
    dev->old_timestamp = cur_time_ns;

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Dump STK71263 FIFO/INT related key registers
 *
 * 用于排查：
 * 1. FIFO 是否正常写入
 * 2. FIFO watermark 是否达到
 * 3. watermark interrupt 是否触发
 * 4. INT pin 配置是否正确
 * 5. sensor 是否真正进入 normal mode
 */
__attribute__ ((unused))static void stk71263_dump_key_regs(void)
{
    uint8_t reg_val = 0;

    uint16_t fifo_cnt = 0;
    uint16_t fifo_wm  = 0;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "========== STK71263 KEY REGS DUMP ==========\n");

    /* CHIP_ID */
    stk71263_read_reg(0x00, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "CHIP_ID        [0x00] = 0x%02X\n", reg_val);

    /* ERR_MSG */
    stk71263_read_reg(0x02, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "ERR_MSG        [0x02] = 0x%02X\n", reg_val);

    /* STATUS */
    stk71263_read_reg(0x03, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "STATUS         [0x03] = 0x%02X\n", reg_val);

    /* INT_STATUS */
    stk71263_read_reg(0x11, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "INT_STATUS     [0x11] = 0x%02X\n", reg_val);

    /* FIFO_LENGTH */
    stk71263_read_reg(0x12, &reg_val);
    fifo_cnt = reg_val;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_LENGTH_0  [0x12] = 0x%02X\n", reg_val);

    stk71263_read_reg(0x13, &reg_val);
    fifo_cnt |= ((reg_val & 0x03) << 8);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_LENGTH_1  [0x13] = 0x%02X\n", reg_val);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_BYTE_CNT         = %u\n", fifo_cnt);

    /* FIFO_WM */
    stk71263_read_reg(0x15, &reg_val);
    fifo_wm = reg_val;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_WM_0      [0x15] = 0x%02X\n", reg_val);

    stk71263_read_reg(0x16, &reg_val);
    fifo_wm |= ((reg_val & 0x03) << 8);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_WM_1      [0x16] = 0x%02X\n", reg_val);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_WATERMARK        = %u\n", fifo_wm);

    /* FIFO_CONFIG_0 */
    stk71263_read_reg(0x17, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_CONFIG_0  [0x17] = 0x%02X\n", reg_val);

    /* FIFO_CONFIG_1 */
    stk71263_read_reg(0x18, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FIFO_CONFIG_1  [0x18] = 0x%02X\n", reg_val);

    /* INT_CTRL_0 */
    stk71263_read_reg(0x19, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "INT_CTRL_0     [0x19] = 0x%02X\n", reg_val);

    /* PWR_CTRL */
    stk71263_read_reg(0x1B, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "PWR_CTRL       [0x1B] = 0x%02X\n", reg_val);

    /* OSR */
    stk71263_read_reg(0x1C, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "OSR            [0x1C] = 0x%02X\n", reg_val);

    /* ODR */
    stk71263_read_reg(0x1D, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "ODR            [0x1D] = 0x%02X\n", reg_val);

    /* INT_CTRL_1 */
    stk71263_read_reg(0x1E, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "INT_CTRL_1     [0x1E] = 0x%02X\n", reg_val);

    /* FILTER */
    stk71263_read_reg(0x1F, &reg_val);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "FILTER         [0x1F] = 0x%02X\n", reg_val);

    if ((fifo_wm != 0) && (fifo_cnt >= fifo_wm)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                         "FIFO watermark reached\n");
    } else {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                         "FIFO watermark NOT reached\n");
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "============================================\n");
}

static int32_t stk71263_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = stk71263_set_odr(dev->info->odr);
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            ret = stk71263_set_work_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = stk71263_set_power(dev, *(uint8_t *)arg);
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

static int32_t stk71263_io_read_data(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        goto error;
    }
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = stk71263_polling_read_frames(dev);
            break;
        case SENSOR_FIFO_MODE:
            ret = stk71263_fifo_read_frames(dev);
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
static int32_t stk71263_init(SensorDevice *dev)
{
    int32_t ret = 0;
    if (!dev) {
        goto error;
    }
    barosensor_power_on(1);//ldo9 set on

    ret = stk71263_check_chip_id();
    if (ret) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;
error:
    barosensor_power_on(0);//ldo9 set off

    return IOT_ERR_S_FAILURE;
}

static void stk71263_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    stk71263_sensor.new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(&stk71263_sensor);
}

static const SensorOps stk71263_ops = {
    .init = stk71263_init,
    .io_read_data = stk71263_io_read_data,
    .control = stk71263_control,
};

static const SensorHardWareInfo stk71263_hw_info = {
    .i2c_dev = BARO_SENSOR_I2C_INDEX,
    .slave_addr = STK71263_I2C_ADDR_LOW,
    .chip_id = STK71263_CHIP_ID_VALUE,
    .gpio_irq_1 = BARO_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = STK71263_MAX_FIFO_LEN,
    .pin_conf_index = 5,
};

static SensorInfo stk71263_info = {
    .fifo_wm = 10,
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .work_mode = SENSOR_FIFO_MODE,
    .hardware_info = &stk71263_hw_info,
};

SensorDevice stk71263_sensor = {
    .ops = &stk71263_ops,
    .name = "stk71263",
    .tag = TAG_BAROMETER,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_BARO_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk71263_info,
    .polling_timer = NULL,
    .polling_period = 400,/* 单位ms，SENSOR_FIFO_POLLING 模式时默认设定400，SENSOR_POLLONG_MODE模式时默认设定40 */
    .polling_timer_callback = stk71263_data_handler,
};
#endif

