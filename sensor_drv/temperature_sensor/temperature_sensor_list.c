#include "temperature_sensor_list.h"
#ifdef USE_TPS_SENSOR_CT7117
#include "ct7117.h"
#endif
#ifdef USE_TPS_SENSOR_NST112
#include "nst112.h"
#endif
#ifdef USE_TPS_SENSOR_NST117
#include "nst117.h"
#endif

#undef LOG_TAG
#define LOG_TAG "temp_drv"

static SensorDevice *tps_sensor;

static SensorDevice *tps_sensor_arr[] = {
#ifdef USE_TPS_SENSOR_CT7117
    &ct7117_tpsensor,
#endif

#ifdef USE_TPS_SENSOR_NST112
    &nst112_tpsensor,
#endif

#ifdef USE_TPS_SENSOR_NST117
    &nst117_tpsensor,
#endif

    NULL,
};

static SensorStatusInfo temp_power_info;

bool temperature_sensor_power_on(int ctl)
{
    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_TEMPERATURE);
#else
        temp_power_info.on = 1;
        temp_power_info.sensor_tag = TAG_TEMPERATURE;
#endif
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_TEMPERATURE);
#else
        temp_power_info.on = 0;
        temp_power_info.sensor_tag = TAG_TEMPERATURE;
#endif
    }

    return true;
}

void temp_sensor_get_power_info(void *arg)
{
    if (arg) {
        memcpy(arg, &temp_power_info, sizeof(temp_power_info));
    }
}

static void tps_sensor_irq_handler(void)
{
    if (!tps_sensor) {
        return;
    }
    tps_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(tps_sensor);
}

int tps_sensor_drv_init(void)
{
    memset(&temp_power_info, 0x0, sizeof(temp_power_info));
    tps_sensor = sensor_register(tps_sensor_arr);
    if (tps_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    if (tps_sensor->info->work_mode == SENSOR_FIFO_MODE) {
        sensor_set_gpio_direction(tps_sensor->info->hardware_info->gpio_irq_1, 0);//input
        sensor_gpio_register_handler(tps_sensor->info->hardware_info->gpio_irq_1, tps_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)tps_sensor_irq_handler);
    }

    return IOT_ERR_SUCCESS;
}
