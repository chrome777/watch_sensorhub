/*
 * ________________________________________________________________________________________________________
 * Copyright (c) 2017 InvenSense Inc. All rights reserved.
 *
 * This software, related documentation and any modifications thereto (collectively “Software”) is subject
 * to InvenSense and its licensors' intellectual property rights under U.S. and international copyright
 * and other intellectual property rights laws.
 *
 * InvenSense and its licensors retain all intellectual property and proprietary rights in and to the Software
 * and any use, reproduction, disclosure or distribution of the Software without an express license agreement
 * from InvenSense is strictly prohibited.
 *
 * EXCEPT AS OTHERWISE PROVIDED IN A LICENSE AGREEMENT BETWEEN THE PARTIES, THE SOFTWARE IS
 * PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED
 * TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT.
 * EXCEPT AS OTHERWISE PROVIDED IN A LICENSE AGREEMENT BETWEEN THE PARTIES, IN NO EVENT SHALL
 * INVENSENSE BE LIABLE FOR ANY DIRECT, SPECIAL, INDIRECT, INCIDENTAL, OR CONSEQUENTIAL DAMAGES, OR ANY
 * DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT,
 * NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE
 * OF THE SOFTWARE.
 * ________________________________________________________________________________________________________
 */

#include "icm42670_pedometer.h"
#include "inv_imu_driver.h"

#ifdef USE_GSENSOR_ICM42670
/* --------------------------------------------------------------------------------------
 *  Static and extern variables
 * -------------------------------------------------------------------------------------- */
static struct sensor_dat_point_t step_data;

static uint64_t step_cnt = 0;
/*
 * Pedometer frequency
 * Use type APEX_CONFIG1_DMP_ODR_t to define pedometer frequency
 * These types are defined in inv_imu_defs.h.
 *
 * \note The frequency modes to run the Pedometer are:
 * APEX_CONFIG1_DMP_ODR_25Hz  (Low Power mode),
 * APEX_CONFIG1_DMP_ODR_50Hz  (Normal mode)
 */
/* defined in inv_imu_dirver.h */
//#define PEDOMETER_FREQUENCY_MODE APEX_CONFIG1_DMP_ODR_25Hz

/* DMP ODR */
static uint8_t dmp_odr_hz;
/* --------------------------------------------------------------------------------------
 *  Functions definition
 * -------------------------------------------------------------------------------------- */
int configure_imu_device_step(void    *func)
{
    int rc = 0;
    ACCEL_CONFIG0_ODR_t acc_freq;
    inv_imu_apex_parameters_t apex_inputs;
    inv_imu_interrupt_parameter_t config_int = { (inv_imu_interrupt_value)0 };

    (void)func;
    /* Disabling FIFO to avoid extra power consumption due to ALP config */
    rc |= inv_imu_configure_fifo(icm42670_sensor, &icm_driver, INV_IMU_FIFO_ENABLED, 10);

    /* Accel frequency should be at least or higher
     * than the Pedometer frequency to properly running the APEX feature
     */
    switch (PEDOMETER_FREQUENCY_MODE) {
        case APEX_CONFIG1_DMP_ODR_25Hz:
            acc_freq = ACCEL_CONFIG0_ODR_25_HZ;
            dmp_odr_hz = 25;
            break;
        case APEX_CONFIG1_DMP_ODR_50Hz:
            acc_freq = ACCEL_CONFIG0_ODR_50_HZ;
            dmp_odr_hz = 50;
            break;
        default:
            return INV_ERROR_BAD_ARG;
    }

    /* Enable accelerometer to feed the APEX Pedometer algorithm */
    rc |= inv_imu_set_accel_frequency(&icm_driver, acc_freq);

    /* Set 2x averaging, in order to minimize power consumption (16x by
       default) */
    rc |= inv_imu_set_accel_lp_avg(&icm_driver, ACCEL_CONFIG1_ACCEL_FILT_AVG_2);

    rc |= inv_imu_enable_accel_low_power_mode(&icm_driver);

    /* Get the default parameters for the APEX features */
    rc |= inv_imu_apex_init_parameters_struct(&icm_driver, &apex_inputs);

    /* Configure the programmable parameters */
    apex_inputs.pedo_amp_th = PEDOMETER_VALID_STEP_THRESHOLD;
    apex_inputs.pedo_step_cnt_th = PEDOMETER_STEP_COUNTER_THRESHOLD;
    apex_inputs.pedo_sb_timer_th = PEDOMETER_NON_WALK_DURATION;
    apex_inputs.pedo_step_det_th = PEDOMETER_STEP_DETECTOR_THRESHOLD;
    apex_inputs.sensitivity_mode = PEDOMETER_SENSITIVITY_MODE;

    /* Configure the programmable parameter for Low Power mode (WoM+Pedometer
       ) or Normal mode */
    if (PEDOMETER_POWER_SAVE_MODE == APEX_CONFIG0_DMP_POWER_SAVE_EN) {
        /* Configure and enable WOM to wake-up the DMP once it goes in power
           save mode */
        rc |= inv_imu_configure_wom(&icm_driver, DEFAULT_WOM_THS, DEFAULT_WOM_THS, DEFAULT_WOM_THS, WOM_CONFIG_WOM_INT_MODE_ANDED, WOM_CONFIG_WOM_INT_DUR_1_SMPL);
        rc |= inv_imu_enable_wom(&icm_driver); /* Enable WOM and disable fifo
                                                  threshold */
        apex_inputs.power_save = APEX_CONFIG0_DMP_POWER_SAVE_EN;
    }
    else {
        apex_inputs.power_save = APEX_CONFIG0_DMP_POWER_SAVE_DIS;
    }

    /* Initializes APEX features */
    rc |= inv_imu_apex_configure_parameters(&icm_driver, &apex_inputs);
    rc |= inv_imu_apex_set_frequency(&icm_driver, PEDOMETER_FREQUENCY_MODE);

    /* Enable the pedometer */
    rc |= inv_imu_apex_enable_pedometer(&icm_driver);

    /* Disable fifo threshold, data ready and WOM interrupts INT1 */
    rc |= inv_imu_get_config_int1(&icm_driver, &config_int);
    config_int.INV_FIFO_THS = INV_IMU_DISABLE;
    config_int.INV_FIFO_FULL = INV_IMU_DISABLE;
    config_int.INV_UI_DRDY = INV_IMU_DISABLE;
    config_int.INV_WOM_X = INV_IMU_DISABLE;
    config_int.INV_WOM_Y = INV_IMU_DISABLE;
    config_int.INV_WOM_Z = INV_IMU_DISABLE;
    config_int.INV_STEP_CNT_OVFL = INV_IMU_ENABLE;
    config_int.INV_STEP_DET = INV_IMU_ENABLE;
    rc |= inv_imu_set_config_int1(&icm_driver, &config_int);

    return rc;
}

int stop_imu_device_step(void)
{
    int rc = 0;

    /* disable the pedometer */
    rc |= inv_imu_apex_disable_pedometer(&icm_driver);

    return rc;
}

int32_t inv_imu_get_step_data(SensorDevice *dev, uint8_t step_detect_status, uint8_t step_cnt_ovflw)
{
    uint64_t irq_timestamp = 0;
    int rc = 0;
    float cadence_step_per_sec = 0;
    float nb_samples = 0;
    struct sensor_dat_point_t pedometer_data;

    if (step_detect_status) {

        inv_imu_apex_step_activity_t apex_data0;
        rc |= inv_imu_apex_get_data_activity(&icm_driver, &apex_data0);

        /* Converting u6.2 to float */
        nb_samples =
            (apex_data0.step_cadence >> 2) + (float)(apex_data0.step_cadence & 0x03) * 0.25;
        cadence_step_per_sec = (float)dmp_odr_hz / nb_samples;

        if (rc != INV_ERROR_SUCCESS) {
            return rc;
        }

        if (step_cnt == apex_data0.step_cnt + step_cnt_ovflw * UINT16_MAX) {
            return rc;
        }

        step_cnt = (uint64_t)(apex_data0.step_cnt) + step_cnt_ovflw * UINT16_MAX;
        pedometer_data.idata = step_cnt;

        switch (apex_data0.activity_class) {
            case APEX_DATA3_ACTIVITY_CLASS_WALK:
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%u: %d steps - cadence: %.2f steps/sec - WALK", (uint32_t)irq_timestamp, (uint32_t)step_cnt, cadence_step_per_sec);
                if (dev->data_buf) {
                    memcpy(dev->data_buf, &pedometer_data, sizeof(struct sensor_dat_point_t));
                    dev->data_len = 1;
                }
                break;
            case APEX_DATA3_ACTIVITY_CLASS_RUN:
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%u: %d steps - cadence: %.2f steps/sec - RUN", (uint32_t)irq_timestamp, (uint32_t)step_cnt, cadence_step_per_sec);
                break;
            default:
                SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "%u: %d steps - cadence: %.2f steps/sec", (uint32_t)irq_timestamp, (uint32_t)step_cnt, cadence_step_per_sec);
                break;
        }
    }

    return rc;
}

static int32_t icm42670_step_init(SensorDevice *dev)
{
    int ret = 0;
    uint8_t chip_id = 0;

    memset(&icm_driver, 0x00, sizeof(struct inv_imu_device));
    inv_imu_sleep_us(3000);
    ret = inv_imu_get_id(dev, &chip_id);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s get id failed", __func__);
        goto error;
    }
    ret = inv_imu_init(&icm_driver, &icm_serif, imu_callback);
    if (ret) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "status = %d\n", ret);
        /*return IOT_ERR_S_FAILURE; */
    }
    icm42670_sensor = &icm42670_accel_sensor;

    return IOT_ERR_SUCCESS;
error:
    return IOT_ERR_S_FAILURE;
}

static int inv_imu_get_status_int1(struct inv_imu_device *s, inv_imu_interrupt_parameter_t *it)
{
    int status = 0;
    uint8_t data;

    status |= inv_imu_read_reg(s, INT_STATUS3, 1, &data);
    it->INV_FF = (inv_imu_interrupt_value)((data & INT_STATUS3_FF_DET_INT_MASK) >> INT_STATUS3_FF_DET_INT_POS);
    it->INV_LOWG = (inv_imu_interrupt_value)((data & INT_STATUS3_LOWG_DET_INT_MASK) >> INT_STATUS3_LOWG_DET_INT_POS);
    it->INV_STEP_DET = (inv_imu_interrupt_value)((data & INT_STATUS3_STEP_DET_INT_MASK) >> INT_STATUS3_STEP_DET_INT_POS);
    it->INV_STEP_CNT_OVFL = (inv_imu_interrupt_value)((data & INT_STATUS3_STEP_CNT_OVF_INT_MASK) >> INT_STATUS3_STEP_CNT_OVF_INT_POS);
    it->INV_TILT_DET = (inv_imu_interrupt_value)((data & INT_STATUS3_TILT_DET_INT_MASK) >> INT_STATUS3_TILT_DET_INT_POS);

    return status;
}

static int32_t icm42670_step_io_read_data(SensorDevice *dev)
{
    int ret = 0;
    inv_imu_interrupt_parameter_t it;

    memset(&it, 0, sizeof(inv_imu_interrupt_parameter_t));
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            break;
        case SENSOR_FIFO_MODE:
            ret = inv_imu_get_status_int1(&icm_driver, &it);
            if (ret) {
                goto error;
            }
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "step the fifo full = %d, fifo threshold = %d, step detect = %d\n", it.INV_FIFO_FULL, it.INV_FIFO_THS, it.INV_STEP_DET);

            if (it.INV_STEP_CNT_OVFL || it.INV_STEP_DET) {
                ret = inv_imu_get_step_data(dev, (uint8_t)(it.INV_STEP_DET), (uint8_t)(it.INV_STEP_CNT_OVFL));
                if (ret) {
                    goto error;
                }
            }
            break;
        default:
            break;
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t icm42670_step_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = configure_imu_device_step(arg);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            ret = stop_imu_device_step();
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

static const SensorOps icm42670_step_ops = {
    .init = icm42670_step_init,
    .io_read_data = icm42670_step_io_read_data,
    .control = icm42670_step_control,
};

static SensorInfo icm42670_step_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .hardware_info = &icm42670_hw_info,
};

SensorDevice icm42670_step_sensor = {
    .ops = &icm42670_step_ops,
    .name = "icm42670_step",
    .tag = TAG_STEP,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &icm42670_step_info,
    .polling_timer = NULL,
    .polling_period = 0,/*ms */
    .polling_timer_callback = NULL,
    .hardware_info = (void *)get_icm42670_hardware_info,
};
#endif
