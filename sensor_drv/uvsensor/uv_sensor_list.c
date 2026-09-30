#include "uv_sensor_list.h"
#ifdef USE_UV_SENSOR_STK38860
#include "stk38860.h"
#endif

#ifdef USE_UV_SENSOR_STK68960_UV
#include "stk68960_common.h"
#endif

#undef LOG_TAG
#define LOG_TAG "uv_drv"

static SensorStatusInfo uv_power_info;
static SensorDevice *uv_sensor;

static SensorDevice *uv_sensor_arr[] = {
#ifdef USE_UV_SENSOR_STK38860
    &stk38860_sensor,
#endif

#ifdef USE_UV_SENSOR_STK68960_UV
    &stk68960_uv_sensor,
#endif

    NULL,
};
bool uv_sensor_power_on(int ctl)
{

    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_UV);
#else
        uv_power_info.sensor_tag = TAG_UV;
        uv_power_info.on = 1;
#endif
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_UV);
#else
        uv_power_info.sensor_tag = TAG_UV;
        uv_power_info.on = 0;
#endif
    }

    return true;
}

void uv_sensor_get_power_info(void *arg)
{
    if (arg) {
        memcpy(arg, &uv_power_info, sizeof(uv_power_info));
    }
}

static void uv_sensor_irq_handler(void)
{
    if (!uv_sensor) {
        return;
    }
    uv_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(uv_sensor);
}

int uv_sensor_drv_init(void)
{
    uv_sensor = sensor_register(uv_sensor_arr);
    if (uv_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (uv_sensor->info->work_mode == SENSOR_FIFO_MODE) {
        sensor_set_gpio_direction(uv_sensor->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(uv_sensor->info->hardware_info->gpio_irq_1, uv_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)uv_sensor_irq_handler);
    }

    return IOT_ERR_SUCCESS;
}
