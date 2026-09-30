#include "lsm6dso_orientation.h"
#include "lsm6dso_reg.h"
#include "lsm6dso_drv.h"

/* orientation功能需要单独使用一路中断引脚INT2,避免shub每次唤醒之后因为多读一个寄存器导致shub工作时间变长 */

#if defined(USE_GSENSOR_LSM6DSO) && defined(USE_LSM6DSO_ORIENTATION)

int lsm6dso_open_orientation_detect(SensorDevice *dev, uint8_t on)
{
    int ret = 0;

    (void)dev;

    /* 判断lsm6dso的gsensor是否处于工作状态，如果处于工作状态则直接设置寄存器，如果不处于工作状态则需要重新设置Sensor的采样频率 */
    SensorDevice *gsensor = NULL;
    gsensor = get_sensor_device(TAG_ACCEL);

    /* 若gsensor没在工作模式单独打开了sensor的orientation功能，需要给sensor设置odr和range参数 */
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
        /* 设置6D事件的触发阈值是倾斜60度，芯片支持50、60、70、80阈值可调 */
        ret = lsm6dsox_6d_threshold_set(get_stmdev_ctx(), LSM6DSOX_DEG_60);
        if (ret) {
            goto error;
        }

        /* 设置6D事件功能使用低通滤波 */
        ret = lsm6dsox_xl_lp2_on_6d_set(get_stmdev_ctx(), PROPERTY_ENABLE);
        if (ret) {
            goto error;
        }

        /* 使能4D模式 6D事件是指±x,±y,±z，4D是关闭了Z轴方向的角度检测 */
        ret = lsm6dsox_4d_mode_set(get_stmdev_ctx(), PROPERTY_ENABLE);
        if (ret) {
            goto error;
        }
    }
    else {
        /* 关闭6D事件的低通滤波功能 */
        ret = lsm6dsox_xl_lp2_on_6d_set(get_stmdev_ctx(), PROPERTY_DISABLE);
        if (ret) {
            goto error;
        }

        /* 关闭4D模式 */
        ret = lsm6dsox_4d_mode_set(get_stmdev_ctx(), PROPERTY_DISABLE);
        if (ret) {
            goto error;
        }
    }

    return ret;

error:

    return IOT_ERR_S_FAILURE;
}

/* 芯片支持将6D事件映射到int1引脚上或者int2引脚上,这里默认将6D事件映射到int2引脚上 */
#ifdef LSM6DSO_ORIENTATION_EVENT_MAP_INT1
static int32_t lsm6dso_orientation_event_map_int1_config(SensorDevice *dev)
{
    int ret = 0;
    lsm6dsox_pin_int1_route_t int1_route;

    if (!dev) {
        goto error;
    }

    /* 获取中断1引脚上映射的中断功能 */
    ret = lsm6dsox_pin_int1_route_get(get_stmdev_ctx(), &int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg lsm6dso_pin_int1_route_get failed ret = 0x%x\n", ret);
        goto error;
    }

    /* 将6D事件在中断1引脚上映射使能 */
    int1_route.six_d = PROPERTY_ENABLE;

    /* 将中断1引脚的中断映射写入寄存器中 */
    ret = lsm6dsox_pin_int1_route_set(get_stmdev_ctx(), int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_INT1_CTRL failed ret = 0x%x", ret);
        goto error;
    }

    /* 设置中断信号为上升沿触发 */
    ret = lsm6dsox_pin_polarity_set(get_stmdev_ctx(), LSM6DSOX_ACTIVE_HIGH);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_CTRL3_C failed ret = 0x%x", ret);
        goto error;
    }

    return ret;

error:
    return IOT_ERR_S_FAILURE;
}

#else
static int32_t lsm6dso_orientation_event_map_int2_config(SensorDevice *dev)
{
    int ret = 0;
    lsm6dsox_pin_int2_route_t int2_route;

    if (!dev) {
        goto error;
    }

    /* 获取中断2引脚上映射的中断功能 */
    ret = lsm6dsox_pin_int2_route_get(get_stmdev_ctx(), NULL, &int2_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg lsm6dso_pin_int2_route_get failed ret = 0x%x\n", ret);
        goto error;
    }

    /* 将6D事件在中断2引脚上映射使能 */
    int2_route.six_d = PROPERTY_ENABLE;

    /* 将中断2引脚的中断映射写入寄存器中 */
    ret = lsm6dsox_pin_int2_route_set(get_stmdev_ctx(), NULL, int2_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_INT2_CTRL failed ret = 0x%x", ret);
        goto error;
    }

    /* 设置中断信号为上升沿触发 */
    ret = lsm6dsox_pin_polarity_set(get_stmdev_ctx(), LSM6DSOX_ACTIVE_HIGH);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_write_reg LSM6DSO_CTRL3_C failed ret = 0x%x", ret);
        goto error;
    }

    return ret;

error:
    return IOT_ERR_S_FAILURE;
}
#endif

int32_t lsm6dso_orientation_get_event(SensorDevice *dev)
{
    int ret = 0;
    lsm6dsox_all_sources_t status;

    if ((!dev) || (!dev->data_buf)) {
        goto error;
    }

    struct sensor_dat_point_t *orientation = (struct sensor_dat_point_t *)(dev->data_buf);

    /* 从状态寄存器中读取6D事件的状态 */
    ret = lsm6dsox_all_sources_get(get_stmdev_ctx(), &status);
    if (ret) {
        goto error;
    }

    /* 没有6D事件产生 */
    if (!status.six_d) {
        return IOT_ERR_SUCCESS;
    }

    orientation->axis = SensorAxisRotationVector;
    orientation->timestamp = sensor_get_ms();
    /* 角度定义与软件方式计算的角度一致
     * UI_ROTATE_0为左手佩戴
     * UI_ROTATE_180为右手佩戴
     * 若后续需求有变化可进行调整
     */
    switch (sensor_get_ui_rotate_degree_value()) {
        case UI_ROTATE_0:
            if (status.six_d_xh) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_0_DEGREE;
            }

            if (status.six_d_xl) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_180_DEGREE;
            }

            if (status.six_d_yh) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_270_DEGREE;
            }

            if (status.six_d_yl) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_90_DEGREE;
            }
            break;
        case UI_ROTATE_180:
            if (status.six_d_xh) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_180_DEGREE;
            }

            if (status.six_d_xl) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_0_DEGREE;
            }

            if (status.six_d_yh) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_90_DEGREE;
            }

            if (status.six_d_yl) {
                orientation->idata = LSM6DSO_ORIENTATION_ROTATE_270_DEGREE;
            }
            break;
        default:
            break;
    }

    dev->data_len = 1; /* 由于1次只产生1组数据这里直接赋值为1 */

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_orientation_init(SensorDevice *dev)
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

    /* 如果gsensor已经初始化过了，这里只需要将6D事件映射到中断引脚上就行 */
    if (get_l6smdso_has_inited()) {
#ifdef LSM6DSO_ORIENTATION_EVENT_MAP_INT1
        ret = lsm6dso_orientation_event_map_int1_config(dev);
#else
        ret = lsm6dso_orientation_event_map_int2_config(dev);
#endif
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
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso orientation init fail, id = %d\n", whoamI);

        goto error;
    }

    /* Restore default configuration */
    lsm6dsox_reset_set(dev_ctx, PROPERTY_ENABLE);
    do {
        lsm6dsox_reset_get(dev_ctx, &rst);
    } while (rst);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lsm6dso orientation init success, id = %d\n", whoamI);

#ifdef LSM6DSO_ORIENTATION_EVENT_MAP_INT1
    ret = lsm6dso_orientation_event_map_int1_config(dev);
#else
    ret = lsm6dso_orientation_event_map_int2_config(dev);
#endif

    if (ret) {
        goto error;
    }

    return IOT_ERR_S_SUCCESS;

error:
    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_orientation_io_read_data(SensorDevice *dev)
{
    uint32_t ret = 0;

    if (!dev) {
        goto error;
    }

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            break;
        case SENSOR_FIFO_MODE:
            ret = lsm6dso_orientation_get_event(dev);
            break;
        case SENSOR_ANYMOTION_INT:
            break;
    }

    return ret;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_orientation_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    switch (cmd) {
        case SENSOR_CTRL_GET_ID:
            if (!arg) {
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
            ret = lsm6dso_open_orientation_detect(dev, 1);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            (void)arg;
            ret = lsm6dso_open_orientation_detect(dev, 0);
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

static const SensorOps lsm6dso_orientation_ops = {
    .init = lsm6dso_orientation_init,
    .io_read_data = lsm6dso_orientation_io_read_data,
    .control = lsm6dso_orientation_control,
};

static SensorInfo lsm6dso_orientation_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .hardware_info = &lsm6dso_hw_info,
};

SensorDevice lsm6dso_orientation_sensor = {
    .ops = &lsm6dso_orientation_ops,
    .name = "lsm6dso_orientation",
    .tag = TAG_ORIENTATION,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_ORIENTATION_IRQ_FLAG,/* 设置区别于gsensor的事件标志为了将orientation功能映射到中断2引脚上 */
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dso_orientation_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_lsm6dso_hardware_info,
};
#endif
