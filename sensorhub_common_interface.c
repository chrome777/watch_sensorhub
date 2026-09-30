#include "sensorhub_common_interface.h"

static body_info_t g_body_info;
static HAL_CHG_STATUS charge_status = HAL_CHG_DISCONNECTED;

void sensor_update_body_info_to_sensorhub(body_info_t *body_info)
{
    memcpy(&g_body_info, body_info, sizeof(body_info_t));
}

void sensor_get_body_info(body_info_t *body_info)
{
    memcpy(body_info, &g_body_info, sizeof(body_info_t));
}

HAL_CHG_STATUS sensor_get_charge_status(void)
{
    return charge_status;
}

void sensor_set_charge_status(uint32_t status)
{
    charge_status = status ? HAL_CHG_CONNECTED : HAL_CHG_DISCONNECTED;
}
