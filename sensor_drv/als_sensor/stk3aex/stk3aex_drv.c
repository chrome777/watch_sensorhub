#include "stk3aex_drv.h"
#include <string.h>
#include "als_list.h"
#include "sensorhub.h"
#include "sensor_als_api.h"

#ifdef USE_ALS_SENSOR_STK3AEX

/* y = STK3AEX_RAW_TO_LUX_ALPHA*x, y是矫正后的lux值 */
#define  STK3AEX_RAW_TO_LUX_ALPHA    0.70f /* 原始值data与实测lux值转换得出 */

#undef LOG_TAG
#define LOG_TAG "als_stk3aex"

struct stk3aex_platform_data local_stk3aex_platform_data;

struct stk3aex_data local_stk3aex_data;

static uint32_t last_als_data = 0;/* 记录上一次光感采集的有效数据ֵ */

static int32_t stk3aex_init(SensorDevice *dev)
{
    unsigned int ret = 0;

    memset(&local_stk3aex_platform_data, 0x0, sizeof(local_stk3aex_platform_data));
    memset(&local_stk3aex_data, 0x0, sizeof(local_stk3aex_data));

    /* 参数设置来自于“问问”提供的驱动代码 */
    local_stk3aex_data.pdata = &local_stk3aex_platform_data;
    local_stk3aex_data.i2c_addr = STK3AEX_FORWARD_SLAVE_ADDR;
    local_stk3aex_data.als_threshold_high = 1000;
    local_stk3aex_data.als_threshold_low = 900;
    local_stk3aex_data.state_val = 0; /* Standby */
    local_stk3aex_data.alsCali = 1;

    local_stk3aex_data.als0_gain_ratio = 1;
    local_stk3aex_data.als1_gain_ratio = 1;

#ifdef STK_FIFO_ENABLE
    local_stk3aex_data.fifo_data_type = STK_FIFO_SEL_DATA_ALS0;
    local_stk3aex_data.fifo_ctrl1_status = local_stk3aex_data.fifo_data_type;
    local_stk3aex_data.fifo_frame_byte = 2;
    local_stk3aex_data.fifo_data_ready = false;
#endif
#ifdef STK_ALS_CALI
    local_stk3aex_data.cali_info.cali_status = STK3AEX_CALI_IDLE;
#endif

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    als_sensor_power_on(1);

    ret = stk3aex_get_pid(&local_stk3aex_data);
    if (ret) {
        printf("stk3aex_get_pid fail!\n");
        return IOT_ERR_S_FAILURE;
    }

    if (!(local_stk3aex_data.PID == 0xE0 || local_stk3aex_data.PID == 0xE5)) {
        als_sensor_power_on(0);
        printf("enter stk3aex_init failed\n");

        return IOT_ERR_S_FAILURE;
    }
    stk3aex_set_sw_reset(&local_stk3aex_data);

    /* Call both init and open functions simultaneously, comment out power off */
    //als_sensor_power_on(ALS_SENSOR_POWER_OFF);

    return IOT_ERR_SUCCESS;

}

static int32_t stk3aex_open(SensorDevice *dev)
{
    int32_t ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);

    /* Call both init and open functions simultaneously, comment out power off */
    als_sensor_power_on(1);
    stk3aex_set_sw_reset(&local_stk3aex_data);

    /* 使能光感 */
    ret |= stk3aex_set_als_power_on(&local_stk3aex_data, 1);

    /* 并配置slow模式下的积分时间，积分时间越长采集原始光的时间越长，采集的数据越多，光感的原始值越大。
     * 避免光感原始值过早满量程，积分时间的值设置较小一点。
     */
    ret |= stk3aex_set_it_slow(&local_stk3aex_data);

    /* 设置快速与慢速模式下的采样时间，即多久采一次光强度 */
    ret |= stk3aex_set_als_sample_time(&local_stk3aex_data);

    /* 设置手动增益模式避免自动增益过早满量程 */
    ret |= stk3aex_set_manual_gain_mode(&local_stk3aex_data);

    /* 设置光感的增益，即信号的放大倍数 */
    ret |= stk3aex_set_gain_level(&local_stk3aex_data);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s init failed ret=0x%x", __func__, ret);
        als_sensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t stk3aex_close(SensorDevice *dev)
{
    int32_t ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);

    /* 关闭光感，使光感处于待机模式 */
    ret = stk3aex_set_als_power_off(&local_stk3aex_data, 1);
    if (ret) {
        als_sensor_power_on(0);

        return IOT_ERR_S_FAILURE;
    }
    als_sensor_power_on(0);

    return IOT_ERR_SUCCESS;
}

/***************************************************************************************************************************************************************
 * 输入shub als log debug命令，查看log亮屏状态下室内日光灯环境下光感读到的值全是Raw = 0，
 * 输入shub i2c err命令，查看als_opt3001出现两次i2c error且时间点刚好在读到Raw = 0之前。
 * 初步怀疑是由于光感传感器使用过程中出现异常导致出现i2c错误，之后通过i2c读取数据虽然没有报i2c错误但是sensor的状态已经不正常导致读到的值全为0。
 * 为规避以上情况，软件代码中在读取sensor数据时出现i2c错误对sensor进行一次reset恢复动作。若恢复成功继续通过i2c读取sensor数据，若恢复不成功使用默认光照lux值对应
 * light level 6不影响用户体验。
 * 因为opt3001 传感器出现了该问题，stk3aex没有出现该问题，但也在stk3aex驱动代码中加入该防护措施。
****************************************************************************************************************************************************************/
static int32_t stk3aex_io_read_data(SensorDevice *dev)
{
    unsigned int ret = 0;
    struct sensor_dat_point_t *point = (struct sensor_dat_point_t *)(dev->data_buf);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s enter", __func__);

    /* 读取光感数据标志是否有效 */
    ret = stk3aex_read_flag_value(&local_stk3aex_data);
    if (ret) {
        goto error;
    }

    if (local_stk3aex_data.als_rdy) {
        /* 读取光感的原始数据 */
        ret = stk3aex_get_als_value(&local_stk3aex_data);
        if (ret) {
            goto error;
        }

        point->ix = (int)((float)local_stk3aex_data.als0_raw_data * STK3AEX_RAW_TO_LUX_ALPHA); /* 单位lux值 */
        last_als_data = point->ix;
    }
    else {
        point->ix = last_als_data; /* 当本次光感数据无效时，使用上一次产生的有效数据 */
    }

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
    dev->data_len = 1; /* 1次只产生1组数据,这里直接赋值为1 */

    return IOT_ERR_SUCCESS;

error:
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get data failed", __func__);

    return IOT_ERR_S_FAILURE;
}

static int32_t stk3aex_control(SensorDevice *dev, int cmd, void *arg)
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
                ret = stk3aex_open(dev);
            }
            else {
                ret = stk3aex_close(dev);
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
#endif
        case SENSOR_CTRL_EXEC_CALIBRATION:
            ret = stk3aex_cali_als(&local_stk3aex_data, NULL);
            break;
        case SENSOR_CTRL_GET_POWER_INFO:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }

            als_sensor_get_power_info(arg);
            break;
        case SENSOR_CTRL_SUSPEND:
            break;
        default:
            break;
    }

    return ret;
}

static void stk3aex_data_handler(sensor_timer_cb_para_t arg)
{
    (void)arg;
    sensor_irq_cb_set_flag(&stk3aex_als_sensor);
}

static const SensorOps stk3aex_ops = {
    .init = stk3aex_init,
    .io_read_data = stk3aex_io_read_data,
    .control = stk3aex_control,
};

static const SensorHardWareInfo stk3aex_hw_info = {
    .i2c_dev = ALS_SENSOR_I2C_INDEX,
    .slave_addr = STK3AEX_FORWARD_SLAVE_ADDR,
    .pin_conf_index = 4,
    .gpio_irq_1 = ALS_SNESOR_GPIO_INT1,
    .int_polarity = SensorEdgeRise,
    .gpio_rst = 0,
    .fifo_max = 10,
    .chip_id = 0xE0,
};

static SensorInfo stk3aex_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 10,
    .work_mode = SENSOR_POLLING_MODE,
    .hardware_info = &stk3aex_hw_info,
};

SensorDevice stk3aex_als_sensor = {
    .ops = &stk3aex_ops,
    .data_buf = NULL,
    .data_len = 0,
    .tag = TAG_ALS,
    .name = "stk3aex",
    .irq_cb_flag = SENSOR_ALS_SENSOR_IRQ_FLAG,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &stk3aex_info,
    .polling_timer = NULL,
    .polling_period = ALS_TIMER_PERIOD,
    .polling_timer_callback = stk3aex_data_handler,
};
#endif
