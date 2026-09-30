#include "shub_rpc_ap.h"

#ifdef SENSOR_HUB_APP
#include "sensorhub_rpc_client.h"

void shub_awake_ap(void)
{
    sensorhub_rpc_awake_ap();
}

#endif
