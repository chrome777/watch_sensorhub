#include "stk68960_common.h"
#include "uv_sensor_list.h"

#ifdef USE_UV_SENSOR_STK68960_UV

#ifndef STK68960_DEFAULT_IT_US
#define STK68960_DEFAULT_IT_US      20000U
#endif

#ifndef STK68960_DEFAULT_GAIN
#define STK68960_DEFAULT_GAIN       STK68960_GAIN_X8
#endif

static int32_t stk68960_uv_open(void)
{
    int32_t ret = IOT_ERR_S_SUCCESS;

    sensor_delay_ms(50); /* power上电至少需要延时35ms 再去读i2c。这里延时50ms */

    ret = stk68960_common_init(STK68960_DEFAULT_IT_US,
                               STK68960_DEFAULT_GAIN);
    if (ret) {
        goto error;
    }

    ret = stk68960_config_continuous_mode();
    if (ret) {
        goto error;
    }

    return ret;

error:

    return IOT_ERR_S_FAILURE;
}

static int32_t stk68960_uv_close(void)
{
    return stk68960_shutdown();
}

static int32_t stk68960_uv_io_read_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    uint16_t als_raw_data;

    struct sensor_dat_point_t *point = (struct sensor_dat_point_t *)(dev->data_buf);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);
    ret = stk68960_read_channel_raw(STK68960_CH_UV, &als_raw_data);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get data failed", __func__);

        return IOT_ERR_S_FAILURE;
    }

    point->ix = als_raw_data;

    if (dev->state & SENSOR_FAIL) {
        if (point->ix == 0) {
            point->ix = 0;
        }
        else {
            dev->state &= ~SENSOR_FAIL;
        }
    }

    point->timestamp = sensor_get_ms();
    dev->data_len = 1;

    return IOT_ERR_SUCCESS;
}

static int32_t stk68960_uv_control(SensorDevice *dev, int cmd, void *arg)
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
                uv_sensor_power_on(1);
                ret = stk68960_uv_open();
                if (ret) {
                    uv_sensor_power_on(0);
                }
            }
            else {
                ret = stk68960_uv_close();
                uv_sensor_power_on(0);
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

            uv_sensor_get_power_info(arg);
            break;
        default:
            break;
    }

    return ret;
}

static int32_t stk68960_uv_init(SensorDevice *dev)
{
    int32_t ret = IOT_ERR_S_SUCCESS;

    if (!dev || !dev->info || !dev->info->hardware_info) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_delay_ms(50); /* power上电至少需要延时35ms 再去读i2c。这里延时50ms */

    uv_sensor_power_on(1);

    ret = stk68960_soft_reset();
    if (ret != IOT_ERR_S_SUCCESS) {
        goto error;
    }

    ret = stk68960_check_chip_id();
    if (ret != IOT_ERR_S_SUCCESS) {
        goto error;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO,
                     "stk68960 init success\n");

    return IOT_ERR_S_SUCCESS;

error:

    uv_sensor_power_on(0);

    return IOT_ERR_S_FAILURE;
}

static void stk68960_uv_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    sensor_irq_cb_set_flag(&stk68960_uv_sensor);
}

static const SensorOps stk68960_uv_ops = {
    .init = stk68960_uv_init,
    .io_read_data = stk68960_uv_io_read_data,
    .control = stk68960_uv_control,
};

static const SensorHardWareInfo stk68960_hw_info = {
    .i2c_dev = UV_SENSOR_I2C_INDEX,
    .slave_addr = STK68960_I2C_ADDR_7BIT,
    .pin_conf_index = 6,
    .gpio_irq_1 = UV_SENSOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 10,
    .chip_id = STK68960_PID_VALUE,
};

static SensorInfo stk68960_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 10,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &stk68960_hw_info,
};

SensorDevice stk68960_uv_sensor = {
    .ops = &stk68960_uv_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_UV,
    .name = "stk68960_uv",
    .irq_cb_flag = SENSOR_UV_SENSOR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk68960_info,
    .polling_timer = NULL,
    .polling_period = UV_TIMER_PERIOD,
    .polling_timer_callback = stk68960_uv_data_handler,
};
#endif

