#include "3in1_sensor_list.h"
#ifdef USE_3IN1_SENSOR_STK33562
#include "stk33562.h"
#endif

#undef LOG_TAG
#define LOG_TAG "3in1_drv"

static SensorDevice *_3in1_sensor;

static SensorDevice *_3in1_sensor_arr[] = {
#ifdef USE_3IN1_SENSOR_STK33562
    &stk33562_sensor,
#endif

    NULL,
};

static void _3in1_sensor_irq_handler(void)
{
    if (!_3in1_sensor) {
        return;
    }
    _3in1_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(_3in1_sensor);
}

int _3in1_sensor_drv_init(void)
{
    _3in1_sensor = sensor_register(_3in1_sensor_arr);
    if (_3in1_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    sensor_set_gpio_direction(_3in1_sensor->info->hardware_info->gpio_irq_1, 0);//input
    sensor_gpio_register_handler(_3in1_sensor->info->hardware_info->gpio_irq_1, _3in1_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)_3in1_sensor_irq_handler);

    return IOT_ERR_S_SUCCESS;
}
