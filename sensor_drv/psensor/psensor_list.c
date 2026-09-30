#include "psensor_list.h"
#ifdef USE_PS_SENSOR_W2101
#include "w2101_drv.h"
#endif

#undef LOG_TAG
#define LOG_TAG "ps_drv"

static SensorDevice *ps_sensor;

static SensorDevice *ps_sensor_arr[] = {
#ifdef USE_PS_SENSOR_W2101
    &w2101_psensor,
#endif
    NULL,
};

static void ps_sensor_irq_handler(void)
{
    if (!ps_sensor) {
        return;
    }
    ps_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(ps_sensor);
}

int ps_sensor_drv_init(void)
{
    ps_sensor = sensor_register(ps_sensor_arr);
    if (ps_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (ps_sensor->info->work_mode == SENSOR_FIFO_MODE) {
        sensor_set_gpio_direction(ps_sensor->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(ps_sensor->info->hardware_info->gpio_irq_1, ps_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)ps_sensor_irq_handler);
    }

    return IOT_ERR_SUCCESS;
}
