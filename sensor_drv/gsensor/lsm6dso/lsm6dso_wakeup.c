#include "lsm6dso_wakeup.h"
#include "lsm6dso_reg.h"
#include "lsm6dso_drv.h"
#include "sensor.h"

#if defined(USE_GSENSOR_LSM6DSO) && defined(USE_LSM6DSO_WAKEUP)

static int32_t lsm6dso_wakeup_event_map_int1_config(SensorDevice *dev, uint8_t on);

static int lsm6dso_open_wakeup_detect(SensorDevice *dev, uint8_t on)
{
    int ret = 0;

    (void)dev;

    SensorDevice *gsensor = NULL;
    gsensor = get_sensor_device(TAG_ACCEL);

    if ((!gsensor) || (gsensor->state == SENSOR_CLOSE)) {
        ret = lsm6dsox_xl_data_rate_set(get_stmdev_ctx(), LSM6DSOX_XL_ODR_417Hz);
        if (ret) {
            goto error;
        }

        ret = lsm6dsox_xl_full_scale_set(get_stmdev_ctx(), LSM6DSOX_2g);
        if (ret) {
            goto error;
        }
    }

    if (on) {
        ret = lsm6dso_wakeup_event_map_int1_config(dev, 1);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s line %d failed", __func__, __LINE__);
            goto error;
        }
        /* 设置唤醒事件使用高通滤波或者斜率检测, HPF or SLOPE filter selection on wake-up and Activity/Inactivity functions
         * 斜率模式使wakeup事件的响应速度更快,例程推荐使用SLOPE的模式。
         */
        ret = lsm6dsox_xl_hp_path_internal_set(get_stmdev_ctx(), LSM6DSOX_USE_SLOPE);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s line %d failed", __func__, __LINE__);
            goto error;
        }

        /* 设置wakeup事件触发的加速度变化的阈值 */
        ret = lsm6dsox_wkup_threshold_set(get_stmdev_ctx(), LSM6DSOX_WAKEUP_THRESHOLD_VALUE);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s line %d failed", __func__, __LINE__);
            goto error;
        }

        /* 设置activity的时间持续超过该阈值触发wakeup事件 */
        ret = lsm6dsox_wkup_dur_set(get_stmdev_ctx(), LSM6DSOX_WAKEUP_DUR_THRESHOLD_VALUE);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s line %d failed", __func__, __LINE__);
            goto error;
        }
    }
    else {
        /* 关闭wakeup事件触发，阈值设置为0 */
        ret = lsm6dsox_wkup_threshold_set(get_stmdev_ctx(), LSM6DSOX_WAKEUP_DISABLE_VALUE);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s line %d failed", __func__, __LINE__);
            goto error;
        }

        ret = lsm6dso_wakeup_event_map_int1_config(dev, 0);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s line %d failed", __func__, __LINE__);
            goto error;
        }
    }

    return ret;

error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_wakeup_event_map_int1_config(SensorDevice *dev, uint8_t on)
{
    int ret = 0;
    lsm6dsox_pin_int1_route_t int1_route;

    if (!dev) {
        goto error;
    }

    /* 获取中断1引脚上映射的中断类型 */
    ret = lsm6dsox_pin_int1_route_get(get_stmdev_ctx(), &int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg lsm6dso_pin_int1_route_get failed ret = 0x%x\n", ret);
        goto error;
    }

    if (on) {
        /* 在中断1引脚上使能wakeup事件 */
        int1_route.wake_up = PROPERTY_ENABLE;
    }
    else {
        int1_route.wake_up = PROPERTY_DISABLE;
    }

    /* 设置中断1引脚上映射wakeup事件 */
    ret = lsm6dsox_pin_int1_route_set(get_stmdev_ctx(), int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_INT1_CTRL failed ret = 0x%x", ret);
        goto error;
    }

    if (on) {
        /* 设置中断信号的触发方式为上升沿触发 */
        ret = lsm6dsox_pin_polarity_set(get_stmdev_ctx(), LSM6DSOX_ACTIVE_HIGH);
        if (ret) {
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_CTRL3_C failed ret = 0x%x", ret);
            goto error;
        }
    }

    return ret;

error:
    return IOT_ERR_S_FAILURE;
}

int32_t lsm6dso_wakeup_get_event(SensorDevice *dev)
{
    int ret = 0;
    lsm6dsox_all_sources_t status;

    if ((!dev) || (!dev->data_buf)) {
        goto error;
    }

    struct sensor_dat_point_t *wakeup_event = (struct sensor_dat_point_t *)(dev->data_buf);

    ret = lsm6dsox_all_sources_get(get_stmdev_ctx(), &status);
    if (ret) {
        goto error;
    }

    if (!status.wake_up) {
        return IOT_ERR_S_SUCCESS;
    }

    /* 暂时没有需求分别判断是x、y或者z轴的加速度变化超过阈值,这里先统一认为是wakeup event */
    if (status.wake_up_x) {
        /* 这是x轴的加速度发生了变化超过阈值*/
    }

    if (status.wake_up_y) {
        /* 这是y轴的加速度发生了变化超过阈值 */
    }

    if (status.wake_up_z) {
        /* 这是z轴的加速度发生了变化超过阈值 */
    }
    wakeup_event->idata = LSM6DSO_WAKEUP_EVENT_VALUE;
    dev->data_len = 1;    /* 获取wakeup事件,由于1次只产生1组数据这里赋值为1 */

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_wakeup_init(SensorDevice *dev)
{
    int ret = 0;

    uint8_t retry = 3;
    uint8_t rst = 1;
    uint8_t whoamI = 0;
    stmdev_ctx_t *dev_ctx = NULL;

    if (!dev) {
        goto error;
    }
    dev_ctx = get_stmdev_ctx();
    dev_ctx->write_reg = lsm6dso_write;
    dev_ctx->read_reg = lsm6dso_read;
    dev_ctx->handle = NULL;

    /* 如果accel先关闭，这里需要重新开启accel，如果先开启了wakeup，后面关闭accel的时候只能关闭fifo的采集数据功能,不能将accel设置为suspend模式 */
    if (get_l6smdso_has_inited()) {
        if (ret) {
            goto error;
        }

        return IOT_ERR_S_SUCCESS;
    }

    /* Check device ID */
    while (retry--) {
        lsm6dsox_device_id_get(dev_ctx, &whoamI);
        if (whoamI == LSM6DSO_ID) {
            break;
        }
    }

    if (whoamI != LSM6DSO_ID) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso wakeup init fail, id = %d\n", whoamI);

        goto error;
    }

    /* Restore default configuration */
    lsm6dsox_reset_set(dev_ctx, PROPERTY_ENABLE);
    do {
        lsm6dsox_reset_get(dev_ctx, &rst);
    } while (rst);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lsm6dso wakeup init success, id = %d\n", whoamI);

    return IOT_ERR_S_SUCCESS;

error:
    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_wakeup_io_read_data(SensorDevice *dev)
{
    uint32_t ret = 0;

    if (!dev) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            break;
        case SENSOR_FIFO_MODE:
            ret = lsm6dso_wakeup_get_event(dev);
            break;
        case SENSOR_ANYMOTION_INT:
            break;
    }

    return ret;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_wakeup_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            *((uint8_t *)arg) = dev->info->hardware_info->chip_id;
            break;
#if 0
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
#endif
        case SENSOR_CTRL_ALGO_INIT:
            (void)arg;
            ret = lsm6dso_open_wakeup_detect(dev, 1);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            (void)arg;
            ret = lsm6dso_open_wakeup_detect(dev, 0);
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

static const SensorOps lsm6dso_wakeup_ops = {
    .init = lsm6dso_wakeup_init,
    .io_read_data = lsm6dso_wakeup_io_read_data,
    .control = lsm6dso_wakeup_control,
};

static SensorInfo lsm6dso_wakeup_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .hardware_info = &lsm6dso_hw_info,
};

SensorDevice lsm6dso_wakeup_sensor = {
    .ops = &lsm6dso_wakeup_ops,
    .name = "lsm6dso_wakeup",
    .tag = TAG_WAKEUP,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG, /* 由于wakeup事件和accel的data都映射到int1引脚上，这里使用accel的事件标志 */
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dso_wakeup_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_lsm6dso_hardware_info,
};
#endif
