#include "qmax981.h"

#ifdef USE_GSENSOR_QMAX981

#define STEP_W_TIME_L                     300
#define STEP_W_TIME_H                     250
#define QMAX981_STEP_RESET_VALUE          0x80
#define QMAX981_STEP_ENABLE_VALUE         0x7F

#define QMAX981_STEP_REG0_VALUE           0x81
#define QMAX981_STEP_REG1_VALUE           0x04
#define QMAX981_STEP_REG2_VALUE           0x06

#define QMAX981_STEP_LPF_MASK             0x3F
#define QMAX981_STEP_LPF_DEFAULT          QMAX981_STEP_LPF_0

#define QMAX981_STEP_START_EN             0x08
#define QMAX981_STEP_AXIS_MASK            0xFC

static int32_t qmax981_enable_step_int(SensorDevice *dev, uint8_t enable)
{
    int ret = 0;
    uint8_t temp_value = 0;

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_MAP0, &temp_value, 1);
    if (ret) {
        goto error;
    }

    temp_value &= ~(0x40);
    if (enable) {
        temp_value |= 0x40;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_INT_MAP0, temp_value);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_EN_0, &temp_value, 1);
    if (ret) {
        goto error;
    }

    temp_value &= ~(0x40);
    if (enable) {
        temp_value |= 0x40;
    }
    ret = Gsensor_I2C_ByteWrite(QMAX981_INT_EN_0, temp_value);
    if (ret) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s: failed", __func__);

    return IOT_ERR_S_FAILURE;
}

__attribute__ ((unused)) static void qmax981_setp_config_dump(void)
{
    int ret = 0;
    uint8_t reg_12, reg_13, reg_14, reg_15, reg_16, reg_19, reg_1e, reg_32, reg_1d, reg_1f;

    ret |= Gsensor_I2C_BufferRead(0x12, &reg_12, 1);
    ret |= Gsensor_I2C_BufferRead(0x13, &reg_13, 1);
    ret |= Gsensor_I2C_BufferRead(0x14, &reg_14, 1);
    ret |= Gsensor_I2C_BufferRead(0x15, &reg_15, 1);
    ret |= Gsensor_I2C_BufferRead(0x16, &reg_16, 1);
    ret |= Gsensor_I2C_BufferRead(0x19, &reg_19, 1);
    ret |= Gsensor_I2C_BufferRead(0x1d, &reg_1d, 1);
    ret |= Gsensor_I2C_BufferRead(0x1e, &reg_1e, 1);
    ret |= Gsensor_I2C_BufferRead(0x1f, &reg_1f, 1);
    ret |= Gsensor_I2C_BufferRead(0x32, &reg_32, 1);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_12 = %x\n", reg_12);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_13 = %x\n", reg_13);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_14 = %x\n", reg_14);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_15 = %x\n", reg_15);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_16 = %x\n", reg_16);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_19 = %x\n", reg_19);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_1d = %x\n", reg_1d);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_1e = %x\n", reg_1e);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_1f = %x\n", reg_1f);
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,"step reg_32 = %x\n", reg_32);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,"qmax981_setp_config_dump failed");
    }
}

/**
 * @brief Open and configure QMAX981/QMA6100P step counter.
 *
 * This function initializes the step counter engine and enables
 * step interrupt.
 *
 * Configuration flow:
 *      1. Reset step counter.
 *      2. Configure step timing/filter parameters.
 *      3. Configure step LPF.
 *      4. Configure step start count threshold.
 *      5. Select step detection axis.
 *      6. Clear step significant threshold.
 *      7. Enable step interrupt.
 *
 * @param dev  Sensor device object.
 * @param func Reserved callback parameter, currently unused.
 *
 * @return
 *      IOT_ERR_S_SUCCESS : step counter opened successfully.
 *      IOT_ERR_S_FAILURE : invalid parameter or I2C failed.
 */
int qmax981_open_step_counter(SensorDevice *dev, void *func)
{
    int ret;
    uint8_t temp_value = 0;

    (void)func;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    /*
     * Reset step counter first, then enable step counter.
     */
    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_REGISTER1,
                                QMAX981_STEP_RESET_VALUE);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_REGISTER1,
                                QMAX981_STEP_ENABLE_VALUE);
    if (ret) {
        goto error;
    }

    /*
     * Configure step recognition parameters.
     * These values are original project tuning parameters.
     */
    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_REGISTER0,
                                QMAX981_STEP_REG0_VALUE);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_REGISTER2,
                                QMAX981_STEP_REG1_VALUE);
    if (ret) {
        goto error;
    }

    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_REGISTER3,
                                QMAX981_STEP_REG2_VALUE);
    if (ret) {
        goto error;
    }

    /*
     * Configure step LPF.
     * STEP_CFG1 low 6 bits are reserved for other step configuration.
     * Clear LPF bits first, then set selected LPF value.
     */
    ret = Gsensor_I2C_BufferRead(QMAX981_STEP_CFG1, &temp_value, 1);
    if (ret) {
        goto error;
    }

    temp_value &= QMAX981_STEP_LPF_MASK;
    temp_value |= QMAX981_STEP_LPF_DEFAULT;

    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_CFG1, temp_value);
    if (ret) {
        goto error;
    }

    /*
     * Configure step start threshold.
     * QMAX981_STEP_START_0 means start count threshold 0.
     */
    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_CFG2,
                                QMAX981_STEP_START_0 | QMAX981_STEP_START_EN);
    if (ret) {
        goto error;
    }

    /*
     * Select all axes for step detection.
     */
    ret = Gsensor_I2C_BufferRead(QMAX981_SELFTEST_REGISTER, &temp_value, 1);
    if (ret) {
        goto error;
    }

    temp_value &= QMAX981_STEP_AXIS_MASK;
    temp_value |= (uint8_t)QMAX981_STEP_AXIS_ALL;

    ret = Gsensor_I2C_ByteWrite(QMAX981_SELFTEST_REGISTER, temp_value);
    if (ret) {
        goto error;
    }

    /*
     * Clear significant step threshold.
     */
    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_SIG_THS, 0x00);
    if (ret) {
        goto error;
    }

    ret = qmax981_enable_step_int(dev, 1);
    if (ret) {
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "%s: success", __func__);

    return IOT_ERR_S_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                     "%s: failed, ret=%d", __func__, ret);

    return IOT_ERR_S_FAILURE;
}


int qmax981_close_step_counter(SensorDevice *dev)
{
    int ret = 0;

    ret = Gsensor_I2C_ByteWrite(QMAX981_STEP_REGISTER0, 0x00);
    if (ret) {
        goto error;
    }

    ret = qmax981_enable_step_int(dev, 0);
    if (ret) {
        goto error;
    }

    return ret;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                     "%s: failed, ret=%d", __func__, ret);

    return IOT_ERR_S_FAILURE;
}

/**
 * @brief Read current step counter value from QMAX981/QMA6100P.
 *
 * QMAX981 step counter is 24-bit:
 *      STEP_CNT_L : bit[7:0]
 *      STEP_CNT_M : bit[15:8]
 *      STEP_CNT_H : bit[23:16]
 *
 * This function reads step count, handles abnormal large jump once,
 * and writes the result into dev->data_buf.
 *
 * @param dev Sensor device object.
 *
 * @return
 *      IOT_ERR_SUCCESS   Read step count successfully.
 *      IOT_ERR_S_FAILURE Invalid parameter or I2C failed.
 */
uint32_t qmax981_custom_get_step(SensorDevice *dev)
{
    struct sensor_dat_point_t pedometer_data;
    uint32_t step_num = 0;
    uint8_t tmp_data[3] = {0};
    int32_t ret;
    static uint32_t step_last = 0;

    if (dev == NULL || dev->data_buf == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    memset(&pedometer_data, 0, sizeof(pedometer_data));

    /*
     * Read 24-bit step counter.
     * The low/middle bytes are continuous from STEP_CNT_L,
     * while high byte is read from STEP_CNT_H.
     */
    ret = Gsensor_I2C_BufferRead(QMAX981_STEP_CNT_L, &tmp_data[0], 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: read STEP_CNT_L/M failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    ret = Gsensor_I2C_BufferRead(QMAX981_STEP_CNT_H, &tmp_data[2], 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: read STEP_CNT_H failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    step_num = ((uint32_t)tmp_data[2] << 16) |
               ((uint32_t)tmp_data[1] << 8)  |
               ((uint32_t)tmp_data[0]);

    /*
     * Filter abnormal step jump.
     *
     * If the difference is too large, read once again to avoid using
     * a transient wrong counter value caused by I2C or register update.
     *
     * Note:
     * This simple check assumes step counter normally increases.
     */
    if ((step_num >= step_last) && ((step_num - step_last) > 100)) {
        ret = Gsensor_I2C_BufferRead(QMAX981_STEP_CNT_L, &tmp_data[0], 2);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                             "%s: reread STEP_CNT_L/M failed, ret=%d",
                             __func__, ret);
            return IOT_ERR_S_FAILURE;
        }

        ret = Gsensor_I2C_BufferRead(QMAX981_STEP_CNT_H, &tmp_data[2], 1);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                             "%s: reread STEP_CNT_H failed, ret=%d",
                             __func__, ret);
            return IOT_ERR_S_FAILURE;
        }

        step_num = ((uint32_t)tmp_data[2] << 16) |
                   ((uint32_t)tmp_data[1] << 8)  |
                   ((uint32_t)tmp_data[0]);
    }

    pedometer_data.idata = step_num;

    memcpy(dev->data_buf,
           &pedometer_data,
           sizeof(struct sensor_dat_point_t));

    dev->data_len = 1;
    step_last = step_num;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "%s: step=%u",
                     __func__, step_num);

    return IOT_ERR_SUCCESS;
}

/**
 * @brief Read and check QMAX981/QMA6100P chip ID.
 *
 * QMA6100P CHIP_ID register is 0x9X. The lower 4 bits are factory
 * information, so only the high 4 bits should be checked.
 *
 * @return
 *      IOT_ERR_SUCCESS   Chip ID is valid.
 *      IOT_ERR_S_FAILURE I2C failed or chip ID is invalid.
 */
static int32_t qmax981_get_chipid(void)
{
    uint8_t chip_id = 0;
    int32_t ret = IOT_ERR_S_FAILURE;
    uint8_t count = 0;

    while (count++ <= 3) {
        ret = Gsensor_I2C_BufferRead(QMAX981_CHIP_ID, &chip_id, 1);
        if (ret == 0) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                             "%s: chip_id=0x%x",
                             __func__, chip_id);

            if ((chip_id & 0xF0) == 0x90) {
                return IOT_ERR_SUCCESS;
            }
        }

        sensor_delay_ms(1);
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                     "%s: invalid chip_id=0x%x, ret=%d",
                     __func__, chip_id, ret);

    return IOT_ERR_S_FAILURE;
}


/**
 * @brief Initialize QMAX981 step counter module.
 *
 * This function only checks chip ID and marks the step module as initialized.
 * If the driver has already been initialized, it returns success directly.
 *
 * @param dev Sensor device object.
 *
 * @return
 *      IOT_ERR_SUCCESS   Step module initialized successfully.
 *      IOT_ERR_S_FAILURE Invalid parameter or chip ID check failed.
 */
static int32_t qmax981_step_init(SensorDevice *dev)
{
    int32_t ret;

    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (get_qmax981_has_inited()) {
        return IOT_ERR_SUCCESS;
    }

    ret = qmax981_get_chipid();
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: get chip id failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    set_qmax981_has_inited(1);

    return IOT_ERR_SUCCESS;
}

/**
 * @brief Read step interrupt source status.
 *
 * Read INT_STATUS1 register and parse step detect flag.
 *
 * @param dev Sensor device object, currently unused.
 * @param int_status Output interrupt status structure.
 *
 * @return
 *      IOT_ERR_SUCCESS   Interrupt status read successfully.
 *      IOT_ERR_S_FAILURE Invalid parameter or I2C failed.
 */
static int32_t qmax981_interrupt_src_detect(SensorDevice *dev,
                                            Qmax981_Interrupt_Status *int_status)
{
    int32_t ret;
    uint8_t temp_value = 0;

    (void)dev;

    if (int_status == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    memset(int_status, 0, sizeof(Qmax981_Interrupt_Status));

    ret = Gsensor_I2C_BufferRead(QMAX981_INT_STATUS1, &temp_value, 1);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: read int status failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    int_status->STEP_DET =
        (temp_value & QMAX981_INT_STEP_FLAG_MASK) >>
        QMAX981_INT_STEP_FLAG_POS;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "%s: INT_STATUS1=0x%x, STEP_DET=%u",
                     __func__,
                     temp_value,
                     int_status->STEP_DET);

    return IOT_ERR_SUCCESS;
}

/**
 * @brief Read step counter data according to current work mode.
 *
 * In polling mode, the step counter is read directly.
 * In FIFO/interrupt mode, the interrupt source is checked first.
 * Step data is read only when STEP_DET is set.
 *
 * @param dev Sensor device object.
 *
 * @return
 *      IOT_ERR_SUCCESS   Step data handled successfully.
 *      IOT_ERR_S_FAILURE Invalid parameter or read failed.
 */
static int32_t qmax981_step_io_read_data(SensorDevice *dev)
{
    Qmax981_Interrupt_Status status;
    int32_t ret = IOT_ERR_SUCCESS;

    if (dev == NULL || dev->info == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    memset(&status, 0, sizeof(Qmax981_Interrupt_Status));

    ret = qmax981_interrupt_src_detect(dev, &status);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: read interrupt status failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG,
                     "%s: work_mode=%d, STEP_DET=%u",
                     __func__,
                     dev->info->work_mode,
                     status.STEP_DET);

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret = qmax981_custom_get_step(dev);
            break;

        case SENSOR_FIFO_MODE:
            if (status.STEP_DET) {
                ret = qmax981_custom_get_step(dev);
            } else {
                dev->data_len = 0;
                ret = IOT_ERR_SUCCESS;
            }
            break;

        case SENSOR_ANYMOTION_INT:
            dev->data_len = 0;
            ret = IOT_ERR_SUCCESS;
            break;

        default:
            dev->data_len = 0;
            ret = IOT_ERR_SUCCESS;
            break;
    }

    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR,
                         "%s: get step failed, ret=%d",
                         __func__, ret);
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t qmax981_step_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
        case SENSOR_CTRL_SET_RANGE:
            break;
        case SENSOR_CTRL_SET_ODR:
            break;
        case SENSOR_CTRL_SET_MODE:
            break;
        case SENSOR_CTRL_SET_POWER:
            break;
        case SENSOR_CTRL_SELF_TEST:
            break;
        case SENSOR_CTRL_GET_INT_STATUS:
            break;
        case SENSOR_CTRL_CLEAR_INT_STATUS:
            break;
        case SENSOR_CTRL_ALGO_INIT:
            ret = qmax981_open_step_counter(dev, arg);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            ret = qmax981_close_step_counter(dev);
            break;
        case SENSOR_CTRL_ALGO_PROCESS:
            break;
        case SENSOR_CTRL_SET_FUNC:
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps qmax981_step_ops = {
    .init = qmax981_step_init,
    .io_read_data = qmax981_step_io_read_data,
    .control = qmax981_step_control,
};

static SensorInfo qmax981_step_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .hardware_info = &qmax981_hw_info,
};

SensorDevice qmax981_step_sensor = {
    .ops = &qmax981_step_ops,
    .name = "qmax981_step",
    .tag = TAG_STEP,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &qmax981_step_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_qmax981_hardware_info,
};
#endif
