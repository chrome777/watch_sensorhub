#include "vad_sensor_list.h"
#include "vad_sensor.h"

static SensorDevice *g_vad_sensor;

static SensorDevice *g_vad_sensor_arr[] = {
#ifdef USE_VAD_SENSOR
    &vad_sensor,
#endif
    NULL,
};

void vad_sensor_irq_handler(void)
{
    if (g_vad_sensor == NULL) {
        return;
    }

    g_vad_sensor->new_timestamp = sensor_get_ms();

    if (g_vad_sensor->irq_cb_flag != 0U) {
        sensor_irq_cb_set_flag(g_vad_sensor);
    }
}

int vad_sensor_drv_init(void)
{
    g_vad_sensor = sensor_register(g_vad_sensor_arr);
    if (g_vad_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_S_SUCCESS;
}
