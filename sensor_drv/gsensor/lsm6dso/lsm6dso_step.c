#include "lsm6dso_step.h"
#include "lsm6dso_reg.h"
#include "lsm6dso_drv.h"

#ifdef USE_GSENSOR_LSM6DSO

int lsm6dso_open_step_counter(SensorDevice *dev)
{
    int ret = 0;
    lsm6dsox_emb_sens_t emb_sens;
    lsm6dsox_pin_int1_route_t int1_route;

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "enter lsm6dso_open_step_counter\n");

    /* Disable I3C interface */
    ret = lsm6dsox_i3c_disable_set(get_stmdev_ctx(), LSM6DSOX_I3C_DISABLE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_step_i3c_disable_set failed ret = 0x%x", ret);
        goto error;
    }

    /* Enable Block Data Update */
    ret = lsm6dsox_block_data_update_set(get_stmdev_ctx(), PROPERTY_ENABLE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_step_block_data_update_set failed ret = 0x%x", ret);
        goto error;
    }

    /* Set full scale */

    ret = lsm6dsox_xl_full_scale_set(get_stmdev_ctx(), get_lsm6dso_accel_sample_range(dev));
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_step_xl_full_scale_set failed ret = 0x%x", ret);
        goto error;
    }

    ret = lsm6dsox_gy_full_scale_set(get_stmdev_ctx(), LSM6DSOX_2000dps);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_step_gy_full_scale_set failed ret = 0x%x", ret);
        goto error;
    }

    ret = lsm6dsox_pedo_sens_set(get_stmdev_ctx(), LSM6DSOX_FALSE_STEP_REJ_ADV_MODE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_pedo_sens_set failed ret = 0x%x\n", ret);
        goto error;
    }
    emb_sens.step = PROPERTY_ENABLE;
    emb_sens.mlc = PROPERTY_ENABLE;
    ret = lsm6dsox_embedded_sens_set(get_stmdev_ctx(), &emb_sens);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_embedded_sens_set failed ret = 0x%x\n", ret);
        goto error;
    }


    ret = lsm6dsox_pin_int1_route_get(get_stmdev_ctx(), &int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_pin_int1_route_get failed ret = 0x%x\n", ret);
        goto error;
    }
    int1_route.step_detector = PROPERTY_ENABLE;
    ret = lsm6dsox_pin_int1_route_set(get_stmdev_ctx(), int1_route);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_pin_int1_route_set failed ret = 0x%x\n", ret);
        goto error;
    }

    /* Configure interrupt pin mode notification */
    ret = lsm6dsox_int_notification_set(get_stmdev_ctx(), LSM6DSOX_BASE_PULSED_EMB_LATCHED);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_int_notification_set failed ret = 0x%x\n", ret);
        goto error;
    }

    ret = lsm6dsox_xl_data_rate_set(get_stmdev_ctx(), LSM6DSOX_XL_ODR_26Hz);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_step_xl_data_rate_set failed ret = 0x%x", ret);
        goto error;
    }

    ret = lsm6dsox_gy_data_rate_set(get_stmdev_ctx(), LSM6DSOX_GY_ODR_OFF);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso_step_gy_data_rate_set failed ret = 0x%x", ret);
        goto error;
    }

    ret = lsm6dsox_steps_reset(get_stmdev_ctx());
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_steps_reset failed ret = 0x%x\n", ret);
        goto error;
    }
    //lsm6dso_register_dump();

    return ret;

error:
    return IOT_ERR_S_FAILURE;
}

int lsm6dso_close_step_counter(SensorDevice *dev)
{
    int ret = 0;
    lsm6dsox_emb_sens_t emb_sens;

    (void)dev;

    ret = lsm6dsox_steps_reset(get_stmdev_ctx());
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_steps_reset failed ret = 0x%x\n", ret);
        goto error;
    }

    ret = lsm6dsox_pedo_sens_set(get_stmdev_ctx(), LSM6DSOX_FALSE_STEP_REJ_ADV_MODE);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_pedo_sens_set failed ret = 0x%x\n", ret);
        goto error;
    }
    emb_sens.step = PROPERTY_DISABLE;
    emb_sens.mlc = PROPERTY_DISABLE;
    ret = lsm6dsox_embedded_sens_set(get_stmdev_ctx(), &emb_sens);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_embedded_sens_set failed ret = 0x%x\n", ret);
        goto error;
    }

    return ret;

error:
    return IOT_ERR_S_FAILURE;
}

uint32_t lsm6dso_custom_get_step(SensorDevice *dev)
{
    int ret = 0;
    struct sensor_dat_point_t pedometer_data;
    uint16_t step_num = 0;

    ret = lsm6dsox_number_of_steps_get(get_stmdev_ctx(), &step_num);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step lsm6dso_number_of_steps_get failed ret = 0x%x\n", ret);
        return IOT_ERR_S_FAILURE;
    }

    pedometer_data.idata = step_num;
    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%s the step = %d", __func__, step_num);
    if (dev->data_buf) {
        memcpy(dev->data_buf, &pedometer_data, sizeof(struct sensor_dat_point_t));
        dev->data_len = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t lsm6dso_step_init(SensorDevice *dev)
{
    uint8_t retry = 3;
    uint8_t rst = 1;
    uint8_t whoamI = 0;
    stmdev_ctx_t *dev_ctx = NULL;

    if (!dev) {
        return IOT_ERR_S_FAILURE;
    }
    dev_ctx = get_stmdev_ctx();
    dev_ctx->write_reg = lsm6dso_write;
    dev_ctx->read_reg = lsm6dso_read;
    dev_ctx->handle = NULL;

    if (get_l6smdso_has_inited()) {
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
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "lsm6dso step init fail, id = %d\n", whoamI);

        return IOT_ERR_S_FAILURE;
    }

    /* Restore default configuration */
    lsm6dsox_reset_set(dev_ctx, PROPERTY_ENABLE);
    do {
        lsm6dsox_reset_get(dev_ctx, &rst);
    } while (rst);

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lsm6dso step init success, id = %d\n", whoamI);

    return IOT_ERR_S_SUCCESS;
}

static int32_t lsm6dso_step_io_read_data(SensorDevice *dev)
{
    uint32_t ret = 0;
    lsm6dsox_all_sources_t status;

    if (!dev) {
        goto error;
    }
    memset(&status, 0x0, sizeof(lsm6dsox_all_sources_t));
    ret = lsm6dsox_all_sources_get(get_stmdev_ctx(), &status);
    if (ret) {
        return IOT_ERR_S_FAILURE;
    }

    SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "lsm6dso step io read step_detected = %d\n", status.step_detector);

    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret |= lsm6dso_custom_get_step(dev);
            break;
        case SENSOR_FIFO_MODE:
            if (status.step_detector) {
                ret |= lsm6dso_custom_get_step(dev);
            }
            break;
        case SENSOR_ANYMOTION_INT:
            break;
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t lsm6dso_step_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = lsm6dso_open_step_counter(dev);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            (void)arg;
            ret = lsm6dso_close_step_counter(dev);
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

static void lsm6dso_step_timer_callback(sensor_timer_cb_para_t para)
{
    (void)para;
    sensor_irq_cb_set_flag(&lsm6dso_step_sensor);
}

static const SensorOps lsm6dso_step_ops = {
    .init = lsm6dso_step_init,
    .io_read_data = lsm6dso_step_io_read_data,
    .control = lsm6dso_step_control,
};

static SensorInfo lsm6dso_step_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .hardware_info = &lsm6dso_hw_info,
};

SensorDevice lsm6dso_step_sensor = {
    .ops = &lsm6dso_step_ops,
    .name = "lsm6dso_step",
    .tag = TAG_STEP,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &lsm6dso_step_info,
    .polling_timer = NULL,
    .polling_period = 10000,/*ms */
    .polling_timer_callback = lsm6dso_step_timer_callback,
    .hardware_info = (void *)get_lsm6dso_hardware_info,
};
#endif
