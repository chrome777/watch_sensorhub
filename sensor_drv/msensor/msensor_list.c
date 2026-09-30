#include "msensor_list.h"
#ifdef USE_MSENSOR_QMC6308
#include "qmc6308.h"
#endif

static SensorDevice *m_sensor;

static SensorDevice *m_sensor_arr[] = {
#ifdef USE_MSENSOR_QMC6308
    &qmc6308_msensor,
#endif
    NULL,
};

__attribute__ ((unused))static void m_sensor_irq_handler(void)
{
    if (!m_sensor) {
        return;
    }
    m_sensor->new_timestamp = sensor_get_ms();
    sensor_irq_cb_set_flag(m_sensor);
}

int mag_sensor_drv_init(void)
{
    m_sensor = sensor_register(m_sensor_arr);
    if (m_sensor == NULL) {
        return IOT_ERR_S_FAILURE;
    }

    return IOT_ERR_SUCCESS;
}
