#include "als_list.h"
#ifdef USE_ALS_SENSOR_STK31860
#include "stk31860.h"
#endif
#ifdef USE_ALS_SENSOR_STK3AEX
#include "stk3aex_drv.h"
#endif
#ifdef USE_ALS_SENSOR_OPT3001
#include "opt3001.h"
#endif
#ifdef USE_ALS_SENSOR_W1160
#include "w1160.h"
#endif

#undef LOG_TAG
#define LOG_TAG "als_drv"

static SensorStatusInfo als_power_info;

static SensorDevice *als_sensor;

/**********************************************************************************************************************
 *目前opt3001、stk3aex和stk31860输出的还是原始采样AD值没有转换成lux值。如果转换成lux值需要使用灯箱进行实测得出对应关系。
 *其中opt3001和stk3aex使用的驱动借鉴了“epic”的提供的驱动代码。
 ***********************************************************************************************************************/
static SensorDevice *als_sensor_arr[] = {
#ifdef USE_ALS_SENSOR_OPT3001
    &opt3001_als_sensor,
#endif

#ifdef USE_ALS_SENSOR_STK3AEX
    &stk3aex_als_sensor,
#endif

#ifdef USE_ALS_SENSOR_STK31860
    &stk31860_als_sensor,
#endif

#ifdef USE_ALS_SENSOR_W1160
    &w1160_als_sensor,
#endif

    NULL,
};

bool als_sensor_power_on(int ctl)
{

    if (ctl) {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_ON, SENSOR_TYPE_ALS);
#else
        als_power_info.sensor_tag = TAG_ALS;
        als_power_info.on = 1;
#endif
    }
    else {
#ifndef SENSOR_HUB_APP
        pmic_sensor_power_set(POWER_OFF, SENSOR_TYPE_ALS);
#else
        als_power_info.sensor_tag = TAG_ALS;
        als_power_info.on = 0;
#endif
    }

    return true;
}

void als_sensor_get_power_info(void *arg)
{
    if (arg) {
        memcpy(arg, &als_power_info, sizeof(als_power_info));
    }
}

static void als_sensor_irq_handler(void)
{
    if (!als_sensor) {
        return;
    }
    als_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(als_sensor);
}

int als_sensor_drv_init(void)
{
    als_sensor = sensor_register(als_sensor_arr);
    if (als_sensor == NULL) {
        printf("als_sensor_drv_init failed\n");
        return IOT_ERR_S_FAILURE;
    }
    memset(&als_power_info, 0x0, sizeof(als_power_info));
    sensor_set_gpio_direction(als_sensor->info->hardware_info->gpio_irq_1, 0);//input
    sensor_gpio_register_handler(als_sensor->info->hardware_info->gpio_irq_1, als_sensor->info->hardware_info->int_polarity, (Sensor_Int_Handler)als_sensor_irq_handler);

    return IOT_ERR_S_SUCCESS;
}
