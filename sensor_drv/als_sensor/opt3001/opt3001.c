#include "opt3001.h"
#include "als_list.h"
#include "sensorhub.h"
#include "sensor_als_api.h"

#ifdef USE_ALS_SENSOR_OPT3001

#define  OPT3001_RAW_TO_LUX_ALPHA    2.8f /* 原始值data与实测lux值转换得出 */

static int32_t opt3001_check_pid(void)
{
    int32_t ret = -1;
    uint8_t buf[2];

    ret = sensor_i2c_read(ALS_SENSOR_I2C_INDEX, opt3001_als_sensor.info->hardware_info->slave_addr, OPT3001_DEVICE_ID_REG, buf, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "opt3001 check pid buf[0] = %x,buf[1] = %x, index = %d\n", buf[0], buf[1], ALS_SENSOR_I2C_INDEX);

        return ret;
    }

    if ((buf[0] == 0x30) && (buf[1] == 0x01)) {
        return IOT_ERR_SUCCESS;
    }
    else {
        return IOT_ERR_S_FAILURE;
    }
}

static int32_t als_opt3001_stk_enable(uint8_t on)
{
    uint16_t reg_value = 0;
    uint8_t buf[2];

    if (on) {
        reg_value = OPT3001_FULL_SCALE_RANGE_VALUE | OPT3001_CONVERSION_100_MS | OPT3001_CONTINUOUS_CONVERSIONS_MODE | OPT3001_ONE_FAULT_COUNT_VALUE;
    }
    else {
        reg_value = OPT3001_FULL_SCALE_RANGE_VALUE | OPT3001_CONVERSION_100_MS | OPT3001_SHUTDOWN_MODE | OPT3001_ONE_FAULT_COUNT_VALUE;
    }
    buf[0] = reg_value >> 8;
    buf[1] = reg_value & 0xff;
    reg_value = buf[1] << 8 | buf[0];
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "opt3007 stk enable write 0x01 reg_value = %x\n", reg_value);

    return sensor_i2c_write(ALS_SENSOR_I2C_INDEX, opt3001_als_sensor.info->hardware_info->slave_addr, OPT3001_CONFIG_REG, (uint8_t *)&reg_value, 2);
}

static int32_t opt3001_init(SensorDevice *dev)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    als_sensor_power_on(1);

    ret = opt3001_check_pid();

    if (ret) {
        als_sensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;

}

static int32_t opt3001_open(SensorDevice *dev)
{
    int32_t ret = 0;

    if (!dev) {
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);

    /* Call both init and open functions simultaneously, comment out power off */
    als_sensor_power_on(1);

    ret = als_opt3001_stk_enable(1);
    if (ret) {
        goto error;
    }

    return IOT_ERR_SUCCESS;

error:

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s init failed ret=0x%x", __func__, ret);
    als_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static int32_t opt3001_close(SensorDevice *dev)
{
    int32_t ret = 0;

    if (!dev) {
        goto error;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);
    ret = als_opt3001_stk_enable(0);
    if (ret) {
        goto error;
    }
    als_sensor_power_on(0);

    return IOT_ERR_SUCCESS;
error:
    als_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

/* 根据实测值将光照的原始数据转换为lux值 */
static void opt3001_raw_data_covert_to_lux(uint16_t raw_data, int *lux)
{
    uint16_t mantissa = 0;
    uint8_t exponent = 0;

    if (!lux) {
        return;
    }

    mantissa = raw_data & 0x0FFF;
    exponent = (raw_data >> 12) & 0x0F;

    *lux = (int)((mantissa * pow(2, exponent)) * OPT3001_RAW_TO_LUX_ALPHA);
}

/***************************************************************************************************************************************************************
 * 输入shub als log debug命令，查看log亮屏状态下室内日光灯环境下光感读到的值全是Raw = 0，
 * 输入shub i2c err命令，查看als_opt3001出现两次i2c error且时间点刚好在读到Raw = 0之前。
 * 初步怀疑是由于光感传感器使用过程中出现异常导致出现i2c错误，之后通过i2c读取数据虽然没有报i2c错误但是sensor的状态已经不正常导致读到的值全为0。
 * 为规避以上情况，软件代码中在读取sensor数据时出现i2c错误对sensor进行一次reset恢复动作。若恢复成功继续通过i2c读取sensor数据，若恢复不成功使用默认光照lux值对应
 * light level 6不影响用户体验。
****************************************************************************************************************************************************************/
static int32_t opt3001_io_read_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    uint16_t als_raw_data;
    uint8_t buf[2];
    int lux = 0;

    struct sensor_dat_point_t *point = (struct sensor_dat_point_t *)(dev->data_buf);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);
    ret = sensor_i2c_read(ALS_SENSOR_I2C_INDEX, opt3001_als_sensor.info->hardware_info->slave_addr, OPT3001_RESULT_REG, buf, 2);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get data failed", __func__);

        /* 若出现i2c错误为了避免opt3001 sensor出现异常，后续读到的光感值都是0，由sensor_run_loop task对opt3001 sensor做一次reset动作 */

        return IOT_ERR_S_FAILURE;
    }

    als_raw_data = ((buf[0] & 0xFF) << 8) | (buf[1]);
    opt3001_raw_data_covert_to_lux(als_raw_data, &lux);
    point->ix = lux;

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

static int32_t opt3001_control(SensorDevice *dev, int cmd, void *arg)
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
                ret = opt3001_open(dev);
            }
            else {
                ret = opt3001_close(dev);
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

static void opt3001_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    sensor_irq_cb_set_flag(&opt3001_als_sensor);
}

static const SensorOps opt3001_ops = {
    .init = opt3001_init,
    .io_read_data = opt3001_io_read_data,
    .control = opt3001_control,
};

static const SensorHardWareInfo opt3001_hw_info = {
    .i2c_dev = ALS_SENSOR_I2C_INDEX,
    .slave_addr = OPT3001_FORWARD_SLAVE_ADDR,
    .pin_conf_index = 4,
    .gpio_irq_1 = ALS_SNESOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 10,
    .chip_id = 0,
};

static SensorInfo opt3001_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 10,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &opt3001_hw_info,
};

SensorDevice opt3001_als_sensor = {
    .ops = &opt3001_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_ALS,
    .name = "opt3001",
    .irq_cb_flag = SENSOR_ALS_SENSOR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &opt3001_info,
    .polling_timer = NULL,
    .polling_period = ALS_TIMER_PERIOD,
    .polling_timer_callback = opt3001_data_handler,
};

#endif
