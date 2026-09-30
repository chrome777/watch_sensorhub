#include "da21x_gsensor.h"

#ifdef USE_GSENSOR_DA217

#define STEP_W_TIME_L   300
#define STEP_W_TIME_H   250

int da217_open_step_counter(SensorDevice *dev, void *func)
{
    int res = 0;
    uint8_t temp_data = 0;

    (void)func;
    res |= gsensor_i2c_write_byte_217(0x2E, 0x80);//reset step

    if (SENSOR_DA267 == get_da21x_sensor_type()) {
        res |= gsensor_i2c_write_byte_217(0x16, 0x87);
        res |= gsensor_i2c_write_byte_217(0x2F, 0xFB); /* Amplitude adjustment */
        res |= gsensor_i2c_write_byte_217(0x31, 0x5d);
        res |= gsensor_i2c_write_byte_217(0x32, 0x00);
        res |= gsensor_i2c_write_byte_217(0x33, 0xa6);
        res |= gsensor_i2c_write_byte_217(0x34, 0x0A);/* when steps get 10,trigger int */
        res |= gsensor_i2c_write_byte_217(0x35, 0x77);
        res |= gsensor_i2c_write_byte_217(0x37, 0x41);
    }
    else {
        /*
           step use ic advise configure
           Reg@0x2F= 0x01;
           Reg@0x30= 0x62;
           Reg@0x31= 0x46;
           Reg@0x32= 0x33;
           Reg@0x33= 0xa2
         */
#if defined __XQ_C403C_ZMD_YHY__
        res |= gsensor_i2c_write_byte_217(NSA_REG_STEP_CONGIF1, 0x31);
#else
        res |= gsensor_i2c_write_byte_217(NSA_REG_STEP_CONGIF1, 0x01);
#endif
        res |= gsensor_i2c_write_byte_217(NSA_REG_STEP_CONGIF2, 0x62);
        res |= gsensor_i2c_write_byte_217(NSA_REG_STEP_CONGIF3, 0x46);
        res |= gsensor_i2c_write_byte_217(NSA_REG_STEP_CONGIF4, 0x33);
        res |= gsensor_i2c_write_byte_217(NSA_REG_STEP_FILTER, 0xa2);
        res |= gsensor_i2c_write_byte_217(NSA_REG_SM_THRESHOL, 0x0A);/* when steps get 10,trigger int */
    }
    res |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_SETTINGS0, &temp_data, 1);
    printf("enter step before %s NSA_REG_INTERRUPT_SETTINGS0 = %x", __func__, temp_data);
    temp_data |= SM_INT_EN;
    res |= gsensor_i2c_write_byte_217(NSA_REG_INTERRUPT_SETTINGS0, temp_data);
    res |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_SETTINGS0, &temp_data, 1);
    printf("enter step after %s NSA_REG_INTERRUPT_SETTINGS0 = %x", __func__, temp_data);
    res |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_MAPPING1, &temp_data, 1);
    printf("enter step before %s NSA_REG_INTERRUPT_MAPPING2 = %x", __func__, temp_data);
    temp_data |= SM_INT1_MAP;
    res |= gsensor_i2c_write_byte_217(NSA_REG_INTERRUPT_MAPPING1, temp_data);
    res |= gsensor_i2c_read_bytes_217(NSA_REG_INTERRUPT_MAPPING1, &temp_data, 1);
    printf("enter step after %s NSA_REG_INTERRUPT_MAPPING2 = %x", __func__, temp_data);

    return res;
}

int da217_close_step_counter(void)
{
    int res = 0;

    if (SENSOR_DA267 == get_da21x_sensor_type()) {
        res = gsensor_i2c_write_byte_217(NSA_REG_STEP_FILTER, 0x23);
    }
    else {
        res = gsensor_i2c_write_byte_217(NSA_REG_STEP_FILTER, 0x22);
    }

    return res;
}

uint32_t da2x7_custom_get_step(SensorDevice *dev)
{
    struct sensor_dat_point_t pedometer_data;
    unsigned char tmp_data[2] = { 0 };
    uint32_t result;
    uint32_t bResult = 0;

    bResult = gsensor_i2c_read_bytes_217(NSA_REG_STEPS_MSB, tmp_data, 2);
    if (bResult) {
        SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "[E]----[%s]: Motion Sensor get step fail!\r\n", __func__);
        return IOT_ERR_S_FAILURE;
    }

    if (SENSOR_DA267 == get_da21x_sensor_type()) {
        result = (tmp_data[0] << 8 | tmp_data[1]);
    }
    else {
        result = (tmp_data[0] << 8 | tmp_data[1]) / 2;
    }
    pedometer_data.idata = result;
    printf("%s the step = %d", __func__, result);
    if (dev->data_buf) {
        memcpy(dev->data_buf, &pedometer_data, sizeof(struct sensor_dat_point_t));
        dev->data_len = 1;
    }

    return IOT_ERR_SUCCESS;
}

static int32_t da215s_step_init(SensorDevice *dev)
{
    Gsensor_Type type = SENSOR_NONE;

    type = (Gsensor_Type)Da2x7_chip_check();
    if (type == SENSOR_NONE) {
        goto error;
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static uint32_t da215s_get_int_status(Da21x_Interrupt_Status *status)
{
    int ret = 0;
    uint8_t temp_data = 0;

    ret |= gsensor_i2c_read_bytes_217(NSA_REG_MOTION_FLAG, &temp_data, 1);
    status->STEP_DET = (Da21x_Interrupt_Flag)((temp_data & STEP_INT_MASK) >> STEP_INT_POS);
    status->TILT_DET = (Da21x_Interrupt_Flag)((temp_data & TILT_INT_MASK) >> TILT_INT_POS);
    status->SM_INT = (Da21x_Interrupt_Flag)((temp_data & SM_INT_MASK) >> SM_INT_POS);

    return ret;
}

static int32_t da215s_step_io_read_data(SensorDevice *dev)
{
    Da21x_Interrupt_Status status;
    uint32_t ret = 0;

    if (!dev) {
        goto error;
    }
    memset(&status, 0, sizeof(Da21x_Interrupt_Status));
    switch (dev->info->work_mode) {
        case SENSOR_POLLING_MODE:
            ret |= da2x7_custom_get_step(dev);
            break;
        case SENSOR_FIFO_MODE:
            ret |= da215s_get_int_status(&status);
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_DEBUG, "da21x step_det = %d", status.SM_INT);
            if (status.SM_INT) {
                ret |= da2x7_custom_get_step(dev);
            }
            break;
        case SENSOR_ANYMOTION_INT:
            break;
    }

    return IOT_ERR_SUCCESS;
error:

    return IOT_ERR_S_FAILURE;
}

static int32_t da215s_step_control(SensorDevice *dev, int cmd, void *arg)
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
            ret = da217_open_step_counter(dev, arg);
            break;
        case SENSOR_CTRL_ALGO_CLEAN_UP:
            ret = da217_close_step_counter();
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

__attribute__ ((unused))static void da21x_step_monitor_timer_callback(uint32_t para)
{
    sensor_irq_cb_set_flag(&da215s_step_sensor);
}

static const SensorOps da215s_step_ops = {
    .init = da215s_step_init,
    .io_read_data = da215s_step_io_read_data,
    .control = da215s_step_control,
};

static SensorInfo da215s_step_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_25HZ,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = SAMPLE_RANGE_32G,
    .hardware_info = &da21x_hw_info,
};

SensorDevice da215s_step_sensor = {
    .ops = &da215s_step_ops,
    .name = "da215s_step",
    .tag = TAG_STEP,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_GSENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &da215s_step_info,
    .polling_timer = NULL,
    .polling_period = 60 * 1000,/*ms */
    .polling_timer_callback = da21x_step_monitor_timer_callback,
    .hardware_info = (void *)get_da215s_hardware_info,
};

#endif
