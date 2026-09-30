#include "qmax981.h"

#ifdef USE_GSENSOR_QMAX981
#include "sensor_activity_recognizer_api.h"

#define QMAX981_CALIBRATION_COUNT       50

static int16_t accel_offset_x;
static int16_t accel_offset_y;
static int16_t accel_offset_z;

static int32_t qmax981_init_prarm(void);

static float sleep_algo_peak_param[] = {
    0.15f,
};

static sensor_algo_init_param_t algo_init_for_sensor[] = {
    {sensor_algo_activity_set_sleep_peak_detection_threshold, sleep_algo_peak_param, sizeof(sleep_algo_peak_param) / sizeof(float), AsrActiRecog}, /* 睡眠算法参数设置 */
    {NULL, NULL, 0, Invalid_},
    /* 可以继续扩展其他算法的参数配置 */
};

static uint8_t qmax981_has_inited;

static struct qmaX981_data g_qmaX981;

static gsensor_support_hardware_info_t qmax981_hardware_info = {
    .support_hardware_step = (HW_STEP && HW_STEP_EN),
    .support_hardware_orientation = (SW_ORIENTATION && HW_ORIENTATION_EN),
};

gsensor_support_hardware_info_t *get_qmax981_hardware_info(void)
{
    return &qmax981_hardware_info;
}

uint8_t get_qmax981_has_inited(void)
{
    return qmax981_has_inited;
}

void set_qmax981_has_inited(uint8_t flag)
{
    qmax981_has_inited = flag;
}

static void qmax981_power_on(void)
{
    /* ldo always on */
}

static void qmax981_power_off(void)
{
    /* ldo always on */
}

/**
 * @brief Parse QMAX981/QMA6100P 14-bit acceleration raw data
 *
 * QMAX981 acceleration output is stored in 14-bit two's complement format:
 *
 *      [MSB][LSB]
 *      bit13~bit6 | bit5~bit0
 *
 * The valid data occupies bits [15:2] after combining,
 * therefore a right shift by 2 bits is required.
 *
 * @param lsb Low byte of acceleration data
 * @param msb High byte of acceleration data
 *
 * @return Parsed signed 14-bit acceleration value
 */
static int16_t qmax981_parse_14bit(uint8_t lsb, uint8_t msb)
{
    int16_t raw;

    raw = (int16_t)((((uint16_t)msb) << 8) | lsb);
    return raw >> 2;
}

/**
 * @brief Convert system sample range to QMAX981 register range value.
 *
 * The upper sensor framework uses SAMPLE_RANGE_xxx to describe the
 * acceleration range. This function converts it to the register value
 * required by QMAX981/QMA6100P.
 *
 * Note:
 * SENSOR framework SAMPLE_RANGE_4G means range from -2G to +2G,
 * so it maps to QMAX981_RANGE_2G.
 *
 * @param dev Sensor device object.
 *
 * @return QMAX981 range register value. Default is QMAX981_RANGE_16G.
 */
uint8_t get_qmax981_accel_sample_range(SensorDevice *dev)
{
    uint8_t sample_range = QMAX981_RANGE_16G;

    if (dev == NULL || dev->info == NULL) {
        return sample_range;
    }

    switch (dev->info->sample_range) {
        case SAMPLE_RANGE_4G:
            sample_range = QMAX981_RANGE_2G;
            break;

        case SAMPLE_RANGE_8G:
            sample_range = QMAX981_RANGE_4G;
            break;

        case SAMPLE_RANGE_16G:
            sample_range = QMAX981_RANGE_8G;
            break;

        case SAMPLE_RANGE_32G:
            sample_range = QMAX981_RANGE_16G;
            break;

        default:
            break;
    }

    return sample_range;
}

/**
 * @brief Write one byte to QMAX981 register through I2C.
 *
 * This is a wrapper of the platform sensor_i2c_write() API.
 * It writes one byte data to the specified register address.
 *
 * @param WriteAddr Register address to write.
 * @param pBuffer Pointer to one-byte write data.
 *
 * @return
 *      0       : write successfully.
 *      others  : I2C write failed.
 */
int32_t Gsensor_I2C_ByteWrite(uint8_t WriteAddr, uint8_t pBuffer)
{
    int ret;

    ret = sensor_i2c_write(qmax981_gsensor.info->hardware_info->i2c_dev,
                           qmax981_gsensor.info->hardware_info->slave_addr,
                           (uint16_t)WriteAddr, &pBuffer, 1);
    return ret;
}


/**
 * @brief Read bytes from QMAX981 register through I2C.
 *
 * This is a wrapper of the platform sensor_i2c_read() API.
 * It reads NumByteToRead bytes from the specified register address.
 *
 * @param ReadAddr Register address to read.
 * @param pBuffer Pointer to receive buffer.
 * @param NumByteToRead Number of bytes to read.
 *
 * @return
 *      0       : read successfully.
 *      others  : I2C read failed.
 */
int32_t Gsensor_I2C_BufferRead(uint8_t ReadAddr,
                               uint8_t *pBuffer,
                               uint16_t NumByteToRead)
{
    int ret;

    if (pBuffer == NULL || NumByteToRead == 0) {
        return IOT_ERR_S_FAILURE;
    }

    ret = sensor_i2c_read(qmax981_gsensor.info->hardware_info->i2c_dev,
                          qmax981_gsensor.info->hardware_info->slave_addr,
                          (uint16_t)ReadAddr,
                          pBuffer,
                          NumByteToRead);
    return ret;
}

/**
 * @brief Configure interrupt output as latched mode.
 *
 * Set LATCH_INT bit in INT_CFG register. In latched mode, once an
 * interrupt is triggered, the interrupt pin keeps active until it is
 * cleared by reading interrupt status register or by related clear logic.
 *
 * @param dev Sensor device object, currently unused.
 *
 * @return
 *      0      : success
 *      others : I2C access failed
 */
__attribute__((unused)) static int32_t qmax981_set_latched(SensorDevice *dev)
{
    int ret;
    uint8_t temp_value = 0;

    (void)dev;

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_CONFIG, &temp_value, 1);
    if (ret) {
        return ret;
    }

    temp_value |= 0x01;

    ret = Gsensor_I2C_ByteWrite(QMAX981_INT_CONFIG, temp_value);
    return ret;
}

/**
 * @brief Clear interrupt output latched mode.
 *
 * Clear LATCH_INT bit in INT_CFG register. In non-latched mode,
 * interrupt pin follows the interrupt status and will be cleared
 * automatically when the interrupt condition disappears or status is read.
 *
 * @param dev Sensor device object, currently unused.
 *
 * @return
 *      0      : success
 *      others : I2C access failed
 */
__attribute__((unused)) static int32_t qmax981_clear_latched(SensorDevice *dev)
{
    int ret;
    uint8_t temp_value = 0;

    (void)dev;

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_CONFIG, &temp_value, 1);
    if (ret) {
        return ret;
    }

    temp_value &= (uint8_t)~0x01;

    ret = Gsensor_I2C_ByteWrite(QMAX981_INT_CONFIG, temp_value);
    return ret;
}


/**
 * @brief Read FIFO interrupt source status.
 *
 * Read INT_STATUS2 register and parse FIFO watermark interrupt and
 * FIFO full interrupt status.
 *
 * @param dev Sensor device object, currently unused.
 * @param int_status Output interrupt status structure.
 *
 * @return
 *      0      : success
 *      others : I2C access failed or invalid parameter
 */
static int32_t qmax981_interrupt_src_detect(SensorDevice *dev,
                                            Qmax981_Interrupt_Status *int_status)
{
    int ret;
    uint8_t temp_value = 0;

    (void)dev;

    if (int_status == NULL) {
        goto error;
    }

    memset(int_status, 0, sizeof(Qmax981_Interrupt_Status));

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_STATUS2, &temp_value, 1);
    if (ret) {
        goto error;
    }

    int_status->FIFO_THS =
        (temp_value & QMAX981_INT_FIFO_WATERMARK_MASK) >>
        QMAX981_INT_FIFO_WATERMARK_POS;

    int_status->FIFO_FULL =
        (temp_value & QMAX981_INT_FIFO_FULL_MASK) >>
        QMAX981_INT_FIFO_FULL_POS;

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Configure accelerometer measurement range.
 *
 * This function writes the range value to QMAX981_RANGE register and updates
 * the internal sensitivity coefficient g_qmax981.lsb_1g.
 *
 * lsb_1g means raw data counts per 1g, used for raw data to mg or m/s^2
 * conversion.
 *
 * For QMA6100/QMAX981_TYPE_6100:
 *      ±2g  : 4096 LSB/g
 *      ±4g  : 2048 LSB/g
 *      ±8g  : 1024 LSB/g
 *      ±16g : 512  LSB/g
 *      ±32g : 256  LSB/g
 *
 * @param range Range register value, such as QMAX981_RANGE_2G.
 *
 * @return
 *      IOT_ERR_SUCCESS   Range configured successfully.
 *      IOT_ERR_S_FAILURE Invalid parameter or I2C operation failed.
 */
static int32_t qmax981_set_range(uint8_t range)
{
    int32_t ret;
    uint8_t temp_value = 0;

    if ((range != QMAX981_RANGE_2G)  &&
        (range != QMAX981_RANGE_4G)  &&
        (range != QMAX981_RANGE_8G)  &&
        (range != QMAX981_RANGE_16G) &&
        (range != QMAX981_RANGE_32G)) {
        range = QMAX981_RANGE_16G;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_RANGE, range);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_RANGE, &temp_value, 1);
    if (ret) {
        goto error;
    }

    if (g_qmaX981.chip_type == QMAX981_TYPE_6981) {
        switch (range) {
            case QMAX981_RANGE_2G:
                g_qmaX981.lsb_1g = 256;
                break;

            case QMAX981_RANGE_4G:
                g_qmaX981.lsb_1g = 128;
                break;

            case QMAX981_RANGE_8G:
                g_qmaX981.lsb_1g = 64;
                break;

            default:
                g_qmaX981.lsb_1g = 256;
                break;
        }
    } else if ((g_qmaX981.chip_type == QMAX981_TYPE_7981) ||
               (g_qmaX981.chip_type == QMAX981_TYPE_6100)) {
        switch (range) {
            case QMAX981_RANGE_2G:
                g_qmaX981.lsb_1g = 4096;
                break;

            case QMAX981_RANGE_4G:
                g_qmaX981.lsb_1g = 2048;
                break;

            case QMAX981_RANGE_8G:
                g_qmaX981.lsb_1g = 1024;
                break;

            case QMAX981_RANGE_16G:
                g_qmaX981.lsb_1g = 512;
                break;

            case QMAX981_RANGE_32G:
                g_qmaX981.lsb_1g = 256;
                break;

            default:
                g_qmaX981.lsb_1g = 4096;
                break;
        }
    } else {
        g_qmaX981.lsb_1g = 4096;
    }

    return IOT_ERR_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Configure QMAX981/QMA6100P output data rate.
 *
 * This function enables active mode first, then configures the ODR register
 * according to sensor->info->odr.
 *
 * QMA6100P ODR register 0x10 low 5 bits:
 *      0x06 : 25Hz
 *      0x05 : 50Hz
 *      0x00 : 100Hz
 *
 * Note:
 *      35Hz is not directly supported by QMA6100P datasheet, so it is mapped
 *      to 50Hz as a fallback.
 *
 * @param sensor Sensor device object.
 *
 * @return
 *      IOT_ERR_SUCCESS   ODR configured successfully.
 *      IOT_ERR_S_FAILURE Invalid parameter or I2C operation failed.
 */
static int32_t qmax981_set_odr(SensorDevice *sensor)
{
    int32_t ret;
    uint8_t temp_value = 0;
    uint8_t odr_value = 0x05; /* Default 50Hz */

    if (sensor == NULL || sensor->info == NULL) {
        goto error;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_MODE, &temp_value, 1);
    if (ret) {
        goto error;
    }

    /*
     * Enable active mode and keep MCLK related setting.
     * bit[7] = 1 means active mode.
     */
    temp_value &= 0xF0;
    temp_value |= 0x84;

    ret = Gsensor_I2C_ByteWrite(QMAX981_MODE, temp_value);
    if (ret) {
        goto error;
    }

    switch (sensor->info->odr) {
        case SENSOR_SAMPLING_FREQUENCY_25HZ:
            odr_value = 0x06;
            break;

        case SENSOR_SAMPLING_FREQUENCY_35HZ:
            /*
             * QMA6100P does not have native 35Hz ODR.
             * Use 50Hz as the nearest supported value.
             */
            odr_value = 0x05;
            break;

        case SENSOR_SAMPLING_FREQUENCY_50HZ:
            odr_value = 0x05;
            break;

        case SENSOR_SAMPLING_FREQUENCY_100HZ:
            odr_value = 0x00;
            break;

        default:
            odr_value = 0x05;
            break;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_ODR, &temp_value, 1);
    if (ret) {
        goto error;
    }

    /*
     * ODR is configured by low 5 bits of register 0x10.
     * Keep high 3 bits unchanged to avoid modifying other configuration bits.
     */
    temp_value &= 0xE0;
    temp_value |= (odr_value & 0x1F);

    ret = Gsensor_I2C_ByteWrite(QMAX981_ODR, temp_value);
    if (ret) {
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: odr=%d, reg=0x%x", __func__, sensor->info->odr, temp_value);

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Enable or disable FIFO interrupt.
 *
 * This function configures FIFO watermark interrupt and FIFO full interrupt.
 *
 * It updates two registers:
 *      QMAX981_INT_MAP1:
 *          Map FIFO watermark/full interrupt to INT1 pin.
 *
 *      QMAX981_INT_EN_1:
 *          Enable FIFO watermark/full interrupt source.
 *
 * @param enable
 *      1 : enable FIFO watermark and FIFO full interrupt.
 *      0 : disable FIFO watermark and FIFO full interrupt.
 *
 * @return
 *      IOT_ERR_S_SUCCESS : operation successful.
 *      IOT_ERR_S_FAILURE : I2C read/write failed.
 */
static int32_t qmax981_enable_fifo_int(uint8_t enable)
{
    int ret = 0;
    uint8_t temp_value = 0;

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_MAP1, &temp_value, 1);
    if (ret) {
        goto error;
    }

    /*
     * Clear FIFO interrupt mapping bits first:
     * bit6: FIFO watermark interrupt map
     * bit5: FIFO full interrupt map
     */
    temp_value &= QMAX981_FIFO_INT_KEEP;

    if (enable) {
        temp_value |= QMAX981_FIFO_INT_MASK;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_INT_MAP1, temp_value);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_EN_1, &temp_value, 1);
    if (ret) {
        goto error;
    }

    /*
     * Clear FIFO interrupt enable bits first:
     * bit6: FIFO watermark interrupt enable
     * bit5: FIFO full interrupt enable
     */
    temp_value &= QMAX981_FIFO_INT_KEEP;

    if (enable) {
        temp_value |= QMAX981_FIFO_INT_MASK;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_INT_EN_1, temp_value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Configure QMAX981/QMA6100P FIFO mode.
 *
 * When wm is greater than 0, FIFO is configured to STREAM mode and
 * watermark interrupt is enabled. In STREAM mode, new acceleration data
 * continues to be written into FIFO. When FIFO is full, the oldest frame
 * will be discarded.
 *
 * When wm is 0, FIFO is configured to BYPASS mode and FIFO interrupt is
 * disabled.
 *
 * @param wm FIFO watermark level.
 *           0  : disable FIFO.
 *           1~64 : enable FIFO stream mode with watermark interrupt.
 *
 * @return
 *      IOT_ERR_S_SUCCESS : FIFO configured successfully.
 *      IOT_ERR_S_FAILURE : I2C access failed.
 */
static int32_t qmax981_fifo_config(uint8_t wm)
{
    int ret;

    if (wm > QMAX981_MAX_FIFO_LEN) {
        wm = QMAX981_MAX_FIFO_LEN;
    }

    if (wm) {
        ret = qmax981_enable_fifo_int(1);
        if (ret) {
            goto error;
        }

        /*
         * FIFO_CFG0:
         * bit[7:6] = 10b : STREAM mode
         * bit[2:0] = 111b: enable X/Y/Z axes into FIFO
         */
        ret = Gsensor_I2C_ByteWrite(QMAX981_FIFO_CONFIG,
                                    QMAX981_FIFO_STREAM_XYZ);
        if (ret) {
            goto error;
        }

        ret = Gsensor_I2C_ByteWrite(QMAX981_FIFO_WTMK, wm);
        if (ret) {
            goto error;
        }
    } else {
        /*
         * Disable FIFO first, then disable FIFO interrupt.
         */
        ret = Gsensor_I2C_ByteWrite(QMAX981_FIFO_CONFIG,
                                    QMAX981_FIFO_MODE_BYPASS);
        if (ret) {
            goto error;
        }

        ret = qmax981_enable_fifo_int(0);
        if (ret) {
            goto error;
        }
    }

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s: failed, wm=%u", __func__, wm);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Configure QMAX981 working mode.
 *
 * This function configures sensor working mode according to
 * sensor->info->work_mode.
 *
 * Supported modes:
 *      SENSOR_POLLING_MODE : disable FIFO, use direct register read.
 *      SENSOR_FIFO_MODE    : enable FIFO with configured watermark.
 *      SENSOR_ANYMOTION_INT: reserved, currently no extra configuration.
 *
 * @param sensor Sensor device object.
 *
 * @return
 *      IOT_ERR_S_SUCCESS : mode configured successfully.
 *      IOT_ERR_S_FAILURE : invalid parameter or configuration failed.
 */
static int32_t qmax981_set_mode(SensorDevice *sensor)
{
    int ret = 0;

    if (sensor == NULL || sensor->info == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    switch (sensor->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = qmax981_fifo_config(0);
            break;

        case SENSOR_FIFO_MODE:
            ret = qmax981_fifo_config(sensor->info->fifo_wm);
            break;

        case SENSOR_ANYMOTION_INT:
            /*
             * TODO: Configure any-motion interrupt if this mode is used later.
             */
            ret = 0;
            break;

        default:
            ret = 0;
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: failed, work_mode=%d",
                         __func__,
                         sensor->info->work_mode);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}

/********************************************************************************************
* before:
* qmax981_set_power function be used for qmax serial device close and open
* now:
* bacause qma6001p have hardware step counter,hardware step counter working with gsensor
*         so gsensor not disable,only close fifo int mode
********************************************************************************************/
static int32_t qmax981_set_power(SensorDevice *dev, uint8_t on)
{
    int32_t ret = 0;
    uint8_t temp_value;

    if (on) {
        qmax981_power_on();
        qmax981_init_prarm();
        ret = Gsensor_I2C_BufferRead(QMAX981_MODE, &temp_value, 1);
        if (ret) {
            goto error;
        }
        temp_value |= 0x80;

        ret = Gsensor_I2C_ByteWrite(QMAX981_MODE, temp_value);
        if (ret) {
            goto error;
        }
    }
    else {
        dev->old_timestamp = 0;
        ret = qmax981_fifo_config(0);//gsensor unable close,because step is always on
        if (ret) {
            goto error;
        }
    }

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

static int32_t qmaX981_get_chipid(void)
{
    uint8_t chip_id = 0;
    int32_t bResult;
    uint8_t count = 0;

    while (count++ <= 3) {
        bResult = Gsensor_I2C_BufferRead(QMAX981_CHIP_ID, &chip_id, 1);

        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "[qmaX981_get_chipid]: read chip id(%x) !\r\n", chip_id);

        if ((chip_id == 0xa9) || (chip_id >= 0xb0 && chip_id <= 0xb6)) {
            g_qmaX981.chip_type = QMAX981_TYPE_6981;
            break;
        }
        else if ((chip_id >= 0xe0) && (chip_id <= 0xe7)) {
            g_qmaX981.chip_type = QMAX981_TYPE_7981;
            break;
        }
        else if (chip_id == 0xe8 || chip_id == 0x90) {
            g_qmaX981.chip_type = QMAX981_TYPE_6100;
        }
        sensor_delay_ms(1);
    }

    return bResult;
}

/**
 * @brief Execute software reset and OTP initialization sequence
 *
 * Reset sequence follows QMA6100P datasheet:
 *
 *      0x36 = 0xB6
 *      delay 1ms
 *      0x36 = 0x00
 *      wait OTP load completed
 *      configure analog registers
 *
 * This function guarantees the device enters a known state
 * before normal operation.
 *
 * @return
 *      - IOT_ERR_SUCCESS : reset completed
 *      - IOT_ERR_S_FAILURE : timeout or communication failure
 */
static uint8_t qmax981_soft_reset(void)
{
    uint8_t reg_0x33 = 0;
    uint8_t reg_0x45 = 0;
    int32_t ret;
    int32_t retry;

    ret = Gsensor_I2C_ByteWrite(0x36, 0xB6);
    if (ret) {
        goto error;
    }

    sensor_delay_ms(1);

    ret = Gsensor_I2C_ByteWrite(0x36, 0x00);
    if (ret) {
        goto error;
    }

    for (retry = 0; retry < QMAX981_INIT_RETRY_MAX; retry++) {
        ret = Gsensor_I2C_BufferRead(0x33, &reg_0x33, 1);
        if ((ret == 0) && ((reg_0x33 & QMAX981_OTP_DONE_MASK) == QMAX981_OTP_DONE_MASK)) {
            break;
        }
        sensor_delay_ms(QMAX981_INIT_RETRY_DELAY_MS);
    }

    if (retry >= QMAX981_INIT_RETRY_MAX) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "qmax981 otp load timeout, reg_0x33=0x%x", reg_0x33);
        goto error;
    }

    ret = Gsensor_I2C_BufferRead(0x11, &reg_0x45, 1);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x11, QMAX981_MODE_MCLK_51K);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x4A, 0x20);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x56, 0x01);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x5F, 0x80);
    if (ret) {
        goto error;
    }

    sensor_delay_ms(1);

    ret = Gsensor_I2C_ByteWrite(0x5F, 0x00);
    if (ret) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Initialize sensor registers
 *
 * Execute recommended initialization sequence
 * defined in QMA6100P datasheet.
 *
 * Configuration includes:
 *      - software reset
 *      - OTP loading
 *      - analog register initialization
 *      - clock configuration
 *
 * @return
 *      - IOT_ERR_SUCCESS
 *      - IOT_ERR_S_FAILURE
 */
static int32_t qmax981_init_prarm(void)
{
    int32_t ret;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "qmax981 init prarm");

    ret = qmax981_soft_reset();
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x11, QMAX981_MODE_MCLK_51K);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x4A, 0x20);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x50, 0x51);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x56, 0x01);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(0x5F, 0x80);
    if (ret) {
        goto error;
    }

    sensor_delay_ms(1);

    ret = Gsensor_I2C_ByteWrite(0x5F, 0x00);
    if (ret) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

static int32_t qmax981_exec_calibration(SensorDevice *dev, void *arg)
{
    uint8_t tmp_data[6] = { 0 };
    uint8_t i = 0;
    int16_t xyz[3];
    int32_t totalx = 0, totaly = 0, totalz = 0;
    uint8_t temp_value = 0;
    int ret = 0;
    uint8_t last_work_mode = SENSOR_FIFO_MODE;

    /* use 100 counter data to caculate offset */
    uint8_t read_data_count = QMAX981_CALIBRATION_COUNT;
    Sensor_Calibration_Data sensor_calibration_data;
    /* x_mg y_mg z_mg be used for compare calibration successed is or not*/
    uint32_t x_mg = 0;
    uint32_t y_mg = 0;
    uint32_t z_mg = 0;

    /* 判断dev->state是否是open状态还是close状态 */
    if (dev->state & SENSOR_OPEN) {
        if (dev->info->work_mode == SENSOR_POLLING_MODE) {
            last_work_mode = SENSOR_POLLING_MODE;
            goto read_data;
        }
        else if (dev->info->work_mode == SENSOR_FIFO_MODE) {
            //切换成polling模式,关闭3S监控定时器
            last_work_mode = SENSOR_FIFO_MODE;
            dev->info->work_mode = SENSOR_POLLING_MODE;
            qmax981_set_mode(dev);
            gsensor_monitor_timer_stop();
            goto read_data;
        }
    }

    /* open qmax981 sensor and get sensistive start */
    qmax981_set_power(dev, 1);
    qmax981_set_range(get_qmax981_accel_sample_range(dev));

    ret |= Gsensor_I2C_BufferRead(QMAX981_MODE, &temp_value, 1);
    temp_value &= 0xF0;
    temp_value |= 0x84;//active device bit7 set 1
    ret |= Gsensor_I2C_ByteWrite(QMAX981_MODE, temp_value);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "qmax981 set factory calibration set qmax981 mode failed");
    }
    /* open qmax981 sensor and get sensistive end */
read_data:
    for (i = 0; i < QMAX981_CALIBRATION_COUNT; i++) {
        ret = Gsensor_I2C_BufferRead(QMAX981_XOUTL, &tmp_data[0], 6);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s read i2c failed\n", __func__);
            goto error;
        }
        xyz[0] = ((tmp_data[1] << 8 | tmp_data[0]));
        xyz[0] >>= 2;
        xyz[1] = ((tmp_data[3] << 8 | tmp_data[2]));
        xyz[1] >>= 2;
        xyz[2] = ((tmp_data[5] << 8 | tmp_data[4]));
        xyz[2] >>= 2;

        /* if read data is invalid, drop the data*/
        if (!xyz[2]) {
            read_data_count--;
            sensor_delay_ms(20);
            continue;
        }

        totalx += (int32_t)xyz[0];
        totaly += (int32_t)xyz[1];
        totalz += (int32_t)xyz[2];

        sensor_delay_ms(20);
    }
    accel_offset_x = (int16_t)(totalx / read_data_count - 0);
    accel_offset_y = (int16_t)(totaly / read_data_count - 0);

    if (totalz > 0) {
        accel_offset_z = (int16_t)(totalz / read_data_count - g_qmaX981.lsb_1g);
    }
    else {
        accel_offset_z = (int16_t)(totalz / read_data_count + g_qmaX981.lsb_1g);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "%s offset_x = %d, offset_y = %d, offset_z = %d", __func__, accel_offset_x, accel_offset_y, accel_offset_z);

    sensor_calibration_data.offset_x = accel_offset_x;
    sensor_calibration_data.offset_y = accel_offset_y;
    sensor_calibration_data.offset_z = accel_offset_z;

    ret = Gsensor_I2C_BufferRead(QMAX981_XOUTL, &tmp_data[0], 6);
    xyz[0] = (int16_t)((tmp_data[1] << 8) | tmp_data[0]);
    xyz[1] = (int16_t)((tmp_data[3] << 8) | tmp_data[2]);
    xyz[2] = (int16_t)((tmp_data[5] << 8) | tmp_data[4]);
    xyz[0] = xyz[0] >> 2;
    xyz[1] = xyz[1] >> 2;
    xyz[2] = xyz[2] >> 2;
    xyz[0] -= accel_offset_x;
    xyz[1] -= accel_offset_y;
    xyz[2] -= accel_offset_z;
    x_mg = abs(xyz[0]) * 1000 / g_qmaX981.lsb_1g;
    y_mg = abs(xyz[1]) * 1000 / g_qmaX981.lsb_1g;
    z_mg = abs(xyz[2]) * 1000 / g_qmaX981.lsb_1g;

    sensor_calibration_data.x = xyz[0] * M_G / g_qmaX981.lsb_1g;
    sensor_calibration_data.y = xyz[1] * M_G / g_qmaX981.lsb_1g;
    sensor_calibration_data.z = xyz[2] * M_G / g_qmaX981.lsb_1g;

    /* allow ±250mg */
    if ((x_mg < 250) && (y_mg < 250) && (z_mg < 1050) && (z_mg > 955)) {
        sensor_calibration_data.success_flag = 1;
    }
    else {
        sensor_calibration_data.success_flag = 0;
    }
    if (arg) {
        memcpy(arg, &sensor_calibration_data, sizeof(Sensor_Calibration_Data));
    }

    /* 恢复sensor之前的工作模式 */
    if (dev->state & SENSOR_OPEN) {
        dev->info->work_mode = last_work_mode;
        qmax981_set_mode(dev);
    }

    return IOT_ERR_SUCCESS;
error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

static int32_t qmax981_set_calibration_data(SensorDevice *dev, void *arg)
{
    (void)dev;
    Sensor_Calibration_Data *data = (Sensor_Calibration_Data *)arg;
    if (data) {
        accel_offset_x = data->offset_x;
        accel_offset_y = data->offset_y;
        accel_offset_z = data->offset_z;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "qmax981 set calibration data,x = %d, y = %d, z = %d\n",
                                            accel_offset_x, accel_offset_y, accel_offset_z);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Read one XYZ acceleration sample from data registers.
 */
static int32_t qmax981_read_raw_xyz(int16_t xyz[3])
{
    uint8_t buf[6];
    int32_t ret;

    if (xyz == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_XOUTL, buf, 6);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    xyz[0] = qmax981_parse_14bit(buf[0], buf[1]);
    xyz[1] = qmax981_parse_14bit(buf[2], buf[3]);
    xyz[2] = qmax981_parse_14bit(buf[4], buf[5]);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Read averaged XYZ acceleration data.
 */
static int32_t qmax981_read_avg_xyz(int16_t xyz[3])
{
    int32_t sum[3] = {0};
    int16_t raw[3];
    int32_t ret;
    uint8_t i;

    if (xyz == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    for (i = 0; i < QMAX981_SELFTEST_SAMPLE_COUNT; i++) {
        ret = qmax981_read_raw_xyz(raw);
        if (ret) {
            return ret;
        }

        sum[0] += raw[0];
        sum[1] += raw[1];
        sum[2] += raw[2];

        sensor_delay_ms(10);
    }

    xyz[0] = (int16_t)(sum[0] / QMAX981_SELFTEST_SAMPLE_COUNT);
    xyz[1] = (int16_t)(sum[1] / QMAX981_SELFTEST_SAMPLE_COUNT);
    xyz[2] = (int16_t)(sum[2] / QMAX981_SELFTEST_SAMPLE_COUNT);

    return IOT_ERR_S_SUCCESS;
}

/**
 * @brief Execute QMA6100P accelerometer self-test.
 *
 * Self-test flow:
 * 1. Save MODE/ODR/SELFTEST register values.
 * 2. Enter active mode.
 * 3. Set ODR to 100Hz and disable LPF.
 * 4. Read normal acceleration data.
 * 5. Enable self-test positive excitation and read data.
 * 6. Enable self-test negative excitation and read data.
 * 7. Check whether positive/negative excitation causes enough response.
 * 8. Restore original registers.
 *
 * @param dev Sensor device object.
 *
 * @return
 *      IOT_ERR_S_SUCCESS : self-test passed.
 *      IOT_ERR_S_FAILURE : self-test failed or I2C failed.
 */
static int32_t qmax981_self_test(SensorDevice *dev, void *arg)
{
    int32_t ret;
    uint8_t old_mode = 0;
    uint8_t old_odr = 0;
    uint8_t old_selftest = 0;
    uint8_t value;
    int16_t normal[3] = {0};
    int16_t st_pos[3] = {0};
    int16_t st_neg[3] = {0};
    int32_t diff_x_mg;
    int32_t diff_y_mg;
    int32_t diff_z_mg;
    Sensor_Self_Test_Result result = {QMAX981_CHIP_ID_VALUE, 0};

    if (g_qmaX981.lsb_1g == 0) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: invalid lsb_1g", __func__);
        return IOT_ERR_S_FAILURE;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_MODE, &old_mode, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_ODR, &old_odr, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_SELFTEST_REG, &old_selftest, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * Enter active mode.
     * 0x11 bit7 = 1, 0x84 is your current driver used active + 51.2K MCLK value.
     */
    value = (old_mode & 0xF0) | 0x84;
    ret = Gsensor_I2C_ByteWrite(QMAX981_MODE, value);
    if (ret) {
        goto restore;
    }

    /*
     * ODR register 0x10:
     * bit[7:5] = NLPF[2:0]
     * bit[4:0] = ODR[4:0]
     *
     * Set NLPF = 000 to disable LPF/HPF.
     * Set ODR  = 0x00, 100Hz.
     */
    value = 0x00;
    ret = Gsensor_I2C_ByteWrite(QMAX981_ODR, value);
    if (ret) {
        goto restore;
    }

    sensor_delay_ms(QMAX981_SELFTEST_DELAY_MS);

    ret = qmax981_read_avg_xyz(normal);
    if (ret) {
        goto restore;
    }

    /*
     * Enable self-test positive excitation.
     */
    value = old_selftest;
    value |= QMAX981_SELFTEST_BIT;
    value |= QMAX981_SELFTEST_SIGN;

    ret = Gsensor_I2C_ByteWrite(QMAX981_SELFTEST_REG, value);
    if (ret) {
        goto restore;
    }

    sensor_delay_ms(QMAX981_SELFTEST_DELAY_MS);

    ret = qmax981_read_avg_xyz(st_pos);
    if (ret) {
        goto restore;
    }

    /*
     * Enable self-test negative excitation.
     */
    value &= (uint8_t)~QMAX981_SELFTEST_SIGN;

    ret = Gsensor_I2C_ByteWrite(QMAX981_SELFTEST_REG, value);
    if (ret) {
        goto restore;
    }

    sensor_delay_ms(QMAX981_SELFTEST_DELAY_MS);

    ret = qmax981_read_avg_xyz(st_neg);
    if (ret) {
        goto restore;
    }

    /*
     * Disable self-test before checking result.
     */
    ret = Gsensor_I2C_ByteWrite(QMAX981_SELFTEST_REG,
                                old_selftest & (uint8_t)~QMAX981_SELFTEST_BIT);
    if (ret) {
        goto restore;
    }

    /*
     * Convert positive-negative response difference to mg.
     */
    diff_x_mg = abs(st_pos[0] - st_neg[0]) * 1000 / g_qmaX981.lsb_1g;
    diff_y_mg = abs(st_pos[1] - st_neg[1]) * 1000 / g_qmaX981.lsb_1g;
    diff_z_mg = abs(st_pos[2] - st_neg[2]) * 1000 / g_qmaX981.lsb_1g;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "%s: normal=(%d,%d,%d), pos=(%d,%d,%d), neg=(%d,%d,%d), diff_mg=(%d,%d,%d)",
                     __func__,
                     normal[0], normal[1], normal[2],
                     st_pos[0], st_pos[1], st_pos[2],
                     st_neg[0], st_neg[1], st_neg[2],
                     diff_x_mg, diff_y_mg, diff_z_mg);

    /*
     * QMA6100P datasheet does not provide fixed pass/fail threshold.
     * Here we judge pass if at least one axis has obvious self-test response.
     */
    if ((diff_x_mg < QMAX981_SELFTEST_MIN_DIFF_MG) &&
        (diff_y_mg < QMAX981_SELFTEST_MIN_DIFF_MG) &&
        (diff_z_mg < QMAX981_SELFTEST_MIN_DIFF_MG)) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: self-test failed", __func__);
        ret = IOT_ERR_S_FAILURE;
    }

    ret = IOT_ERR_S_SUCCESS;

restore:

    if (ret) {
        result.success = 0;
    }
    else {
        result.success = 1;
    }
    memcpy(arg, (void *)&result, sizeof(Sensor_Self_Test_Result));

    Gsensor_I2C_ByteWrite(QMAX981_SELFTEST_REG, old_selftest);
    Gsensor_I2C_ByteWrite(QMAX981_ODR, old_odr);
    Gsensor_I2C_ByteWrite(QMAX981_MODE, old_mode);

    return ret;
}

/* sensor.c probe create mutex, invoke sensor->ops->init */
static int32_t qmax981_init(SensorDevice *dev)
{
    int bResult = 0;

    if (!dev) {
        goto error;
    }

    if (get_qmax981_has_inited()) {
        qmax981_init_prarm();

        return IOT_ERR_SUCCESS;
    }
    qmax981_power_on();
    bResult = qmaX981_get_chipid();

    if (bResult) {
        goto error;
    }

    if (QMAX981_TYPE_UNKNOW == g_qmaX981.chip_type) {
        goto error;
    }

    if (g_qmaX981.chip_type == QMAX981_TYPE_7981 || g_qmaX981.chip_type == QMAX981_TYPE_6100) {
        qmax981_init_prarm();
    }
    set_qmax981_has_inited(1);
    qmax981_power_off();

    return IOT_ERR_SUCCESS;

error:
    qmax981_power_off();
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

static int32_t qmax981_read_data_polling(SensorDevice *dev)
{
    int ret = 0;
    uint8_t fifo_buf[6];
    int16_t xyz[3];
    float x, y, z;
    struct sensor_dat_point_t *dst_buf = NULL;
    dev->data_len = 0;
    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);

    ret = Gsensor_I2C_BufferRead(QMAX981_XOUTL, &fifo_buf[0], 6);
    xyz[0] = (int16_t)((fifo_buf[1] << 8) | fifo_buf[0]);
    xyz[1] = (int16_t)((fifo_buf[3] << 8) | fifo_buf[2]);
    xyz[2] = (int16_t)((fifo_buf[5] << 8) | fifo_buf[4]);
    xyz[0] = xyz[0] >> 2;
    xyz[1] = xyz[1] >> 2;
    xyz[2] = xyz[2] >> 2;
    xyz[0] -= accel_offset_x;
    xyz[1] -= accel_offset_y;
    xyz[2] -= accel_offset_z;

    x = xyz[0] * M_G / g_qmaX981.lsb_1g;
    y = xyz[1] * M_G / g_qmaX981.lsb_1g;
    z = xyz[2] * M_G / g_qmaX981.lsb_1g;
    dst_buf->timestamp = sensor_get_ms() * 1000000;
    dst_buf->axis = TripleAxisSensorEvent;
    dst_buf->x = x;
    dst_buf->y = y;
    dst_buf->z = z;
    dev->data_len = 1;

    return ret;
}

/**
 * @brief Read and parse FIFO data by burst read.
 *
 * QMA6100P FIFO supports continuous read from FIFO_DATA register.
 * When FIFO_CH is configured as XYZ, one FIFO frame contains 6 bytes:
 *
 *      XLSB XMSB YLSB YMSB ZLSB ZMSB
 *
 * This function reads all available FIFO frames in one I2C transaction,
 * then parses each frame and stores it into dev->data_buf.
 *
 * @param dev Sensor device object.
 *
 * @return
 *      0       : success.
 *      others  : I2C failed or invalid parameter.
 */
static int32_t qmax981_read_fifo_data(SensorDevice *dev)
{
    uint64_t cur_time_ns = 0;
    int ret = 0;
    uint8_t i = 0;
    uint8_t data_count = 0;
    uint16_t read_len = 0;
    int16_t xyz[3];
    int16_t temp_xyz[3];
    struct sensor_dat_point_t *dst_buf = NULL;

    if (dev == NULL || dev->data_buf == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;
    dst_buf = (struct sensor_dat_point_t *)(dev->data_buf);

    ret = Gsensor_I2C_BufferRead(QMAX981_FIFO_STATE, &data_count, 1);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * FIFO_STATE stores FIFO frame count.
     * QMA6100P FIFO depth is 64 frames.
     */
    if (data_count > QMAX981_MAX_FIFO_LEN) {
        data_count = QMAX981_MAX_FIFO_LEN;
    }

    if (data_count == 0) {
        return IOT_ERR_S_SUCCESS;
    }

    read_len = data_count * QMAX981_FIFO_FRAME_SIZE;
    int buf_size = round_up(read_len , __DMA_ALIGNED_LINE_SIZE);
    uint8_t fifo_buf[buf_size] __attribute__((aligned(32))); /* byte0:tag byte1 -byte7 is x, y, z data */

    update_sensor_dev_interval_time(dev, data_count);
    cur_time_ns = dev->new_timestamp - data_count * dev->interval_time;

    /*
     * Burst read FIFO data from FIFO_DATA register.
     * FIFO_DATA is a FIFO window register, each byte read moves
     * the internal FIFO read pointer automatically.
     */
    ret = Gsensor_I2C_BufferRead(QMAX981_FIFO_DATA, fifo_buf, read_len);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * Reconfigure FIFO after read.
     * Datasheet notes FIFO may need FIFO_MODE reconfiguration
     * to continue collecting data after FIFO access/config changes.
     */
    ret = Gsensor_I2C_ByteWrite(QMAX981_FIFO_CONFIG,
                                QMAX981_FIFO_MODE_STREAM | QMAX981_FIFO_CH_XYZ);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    for (i = 0; i < data_count; i++) {
        uint8_t *frame = &fifo_buf[i * QMAX981_FIFO_FRAME_SIZE];

        xyz[0] = qmax981_parse_14bit(frame[0], frame[1]);
        xyz[1] = qmax981_parse_14bit(frame[2], frame[3]);
        xyz[2] = qmax981_parse_14bit(frame[4], frame[5]);

        gsensor_adjust_axis_direction(TAG_ACCEL, xyz[0] - accel_offset_x, xyz[1] - accel_offset_y, \
                                      xyz[2] - accel_offset_z, \
                                      &temp_xyz[0], &temp_xyz[1], &temp_xyz[2]);

        dst_buf->timestamp = cur_time_ns;
        dst_buf->axis = TripleAxisSensorEvent;
        dst_buf->x = temp_xyz[0];
        dst_buf->y = temp_xyz[1];
        dst_buf->z = temp_xyz[2];
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "qma6100p ts=%lld x=%d y=%d z=%d",
                         cur_time_ns,
                         xyz[0],
                         xyz[1],
                         xyz[2]);

        cur_time_ns += dev->interval_time;
        dst_buf++;
        dev->data_len++;

        if (dev->data_len >= QMAX981_MAX_FIFO_LEN) {
            break;
        }
    }

    dev->old_timestamp = cur_time_ns;

    return IOT_ERR_S_SUCCESS;
}

static int32_t qmax981_io_read_data(SensorDevice *dev)
{
    int ret = 0;
    Qmax981_Interrupt_Status interrupt_status;

    if (!dev) {
        goto error;
    }

    ret = qmax981_interrupt_src_detect(dev, &interrupt_status);
    if (ret) {
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "fifo_full = %d, fifo_ths = %d\n",interrupt_status.FIFO_FULL,interrupt_status.FIFO_THS);

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = qmax981_read_data_polling(dev);
            break;
        case SENSOR_FIFO_MODE:
            if ((interrupt_status.FIFO_FULL) || (interrupt_status.FIFO_THS)) {
                ret = qmax981_read_fifo_data(dev);
            }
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

static int32_t qmax981_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = qmax981_set_range(get_qmax981_accel_sample_range(dev));
            dev->info->senstive = g_qmaX981.lsb_1g;
            break;
        case SENSOR_CTRL_SET_ODR:
            (void)arg;
            ret = qmax981_set_odr(dev);
            break;
        case SENSOR_CTRL_SET_MODE:
            (void)arg;
            ret = qmax981_set_mode(dev);
            break;
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmax981_set_power(dev, *(uint8_t *)arg);
            break;
        case SENSOR_CTRL_SELF_TEST:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmax981_self_test(dev, arg);
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        case SENSOR_CTRL_EXEC_CALIBRATION:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmax981_exec_calibration(dev, arg);
            break;
        case SENSOR_CTRL_SET_CALIBRATION_DATA:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = qmax981_set_calibration_data(dev, arg);
            break;
        case SENSOR_CTRL_SOFT_RESET:
            ret = qmax981_soft_reset();
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps qmax981_ops = {
    .init = qmax981_init,
    .io_read_data = qmax981_io_read_data,
    .control = qmax981_control,
};

const SensorHardWareInfo qmax981_hw_info = {
    .i2c_dev = G_SENSOR_I2C_INDEX,
    .slave_addr = QMAX981_SLAVE_ADDR,
    .pin_conf_index = 0,
    .gpio_irq_1 = G_SENSOR_GPIO_INT1,
    .gpio_irq_2 = G_SENSOR_GPIO_INT2,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = QMAX981_MAX_FIFO_LEN,
    .chip_id = QMAX981_CHIP_ID_VALUE,
};

/*if need support more sports function, sensor odr set 35hz*/
static SensorInfo qmax981_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .senstive = 512,
    .hardware_info = &qmax981_hw_info,
    .algo_init_param = algo_init_for_sensor,
};

SensorDevice qmax981_gsensor = {
    .ops = &qmax981_ops,
    .name = "qmax981",
    .tag = TAG_ACCEL,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &qmax981_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_qmax981_hardware_info,
};
#endif
