#include "vad_sensor.h"

#include <stddef.h>
#include <stdint.h>

#include "sensor_board_api.h"
#include "sensor.h"

#ifdef USE_VAD_SENSOR

int vad_sensor_read_raw(uint32_t *raw)
{
    sasos_i2c_t i2c_dev = (sasos_i2c_t)VAD_SENSOR_I2C_INDEX;
    uint8_t data[VAD_REG_DATA_LEN] = {0};
    int ret;

    if (raw == NULL)
    {
        return -1;
    }

    *raw = 0;

    sasos_i2c_acquire(i2c_dev);

    ret = sasos_i2c_read_regs(i2c_dev,
                              (uint16_t)VAD_I2C_SLAVE_ADDR,
                              (uint32_t)VAD_RESULT_REG_ADDR,
                              data,
                              sizeof(data),
                              I2C_REG32);

    sasos_i2c_release(i2c_dev);

    if (ret != 0)
    {
        return ret;
    }

    *raw = ((uint32_t)data[0] << 24) |
           ((uint32_t)data[1] << 16) |
           ((uint32_t)data[2] << 8)  |
           ((uint32_t)data[3]);

    return 0;
}

static int32_t vad_sensor_init(SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 0;
    dev->old_timestamp = 0;

    return IOT_ERR_S_SUCCESS;
}

static int32_t vad_sensor_read_event(SensorDevice *dev)
{
    uint32_t raw;
    int ret;

    if ((dev == NULL) || (dev->data_buf == NULL)) {
        return IOT_ERR_S_FAILURE;
    }
    struct sensor_dat_point_t *points = (struct sensor_dat_point_t *)(dev->data_buf);
    dev->data_len = 0;

    ret = vad_sensor_read_raw(&raw);
    if (ret != 0) {
        return IOT_ERR_S_FAILURE;
    }

    dev->data_len = 1;
    points->axis = SingleAxisIntSensorEvent;
    points->timestamp = (uint64_t)(sensor_get_ms());
    points->ix = raw;

    return IOT_ERR_S_SUCCESS;
}

static int32_t vad_sensor_io_read_data(SensorDevice *dev)
{
    if ((dev == NULL) || (dev->info == NULL)) {
        return IOT_ERR_S_FAILURE;
    }

    return vad_sensor_read_event(dev);
}

static int32_t vad_set_power(SensorDevice *dev, uint8_t enable)
{
    if (dev == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (enable == 1) {
        dev->irq_cb_flag = SENSOR_VAD_SENSOR_IRQ_FLAG;
        return IOT_ERR_S_SUCCESS;
    }

    if (enable == 0) {
        dev->irq_cb_flag = 0;
        dev->new_timestamp = 0;
        dev->data_len = 0;
        return IOT_ERR_S_SUCCESS;
    }

    return IOT_ERR_S_FAILURE;
}

static int32_t vad_sensor_control(SensorDevice *dev, int cmd, void *arg)
{
    int ret = 0;

    if ((dev == NULL) || (dev->info == NULL)) {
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
        case SENSOR_CTRL_SET_POWER:
            if (!arg) {
                ret = IOT_ERR_S_FAILURE;
                break;
            }
            ret = vad_set_power(dev, *(uint8_t *)(arg));
            break;
        default:
            break;
    }

    return ret;
}

static const SensorOps g_vad_sensor_ops = {
    .init = vad_sensor_init,
    .io_read_data = vad_sensor_io_read_data,
    .control = vad_sensor_control,
};

static const SensorHardWareInfo g_vad_sensor_hw_info = {
    .i2c_dev = VAD_SENSOR_I2C_INDEX,
    .pin_conf_index = 7,
    .slave_addr = VAD_I2C_SLAVE_ADDR,
    .int_polarity = SensorEdgeFall,
    .fifo_max = VAD_SENSOR_FIFO_MAX,
    .chip_id = 0,
    .pull_mode = PullUp,
};

static SensorInfo g_vad_sensor_info = {
    .odr = SENSOR_SAMPLING_FREQUENCY_NOT_SET,
    .fifo_wm = 10,
    .work_mode = SENSOR_FIFO_MODE,
    .sample_range = 0,
    .hardware_info = &g_vad_sensor_hw_info,
};

SensorDevice vad_sensor = {
    .ops = &g_vad_sensor_ops,
    .name = "vad_sensor",
    .tag = TAG_VAD,
    .data_buf = NULL,
    .irq_cb_flag = SENSOR_VAD_SENSOR_IRQ_FLAG,
    .data_len = 0,
    .mutex = SENSOR_INVALID_MUTEX_ID,
    .info = &g_vad_sensor_info,
    .polling_timer = NULL,
    .polling_period = 0,
    .polling_timer_callback = NULL,
};
#endif
