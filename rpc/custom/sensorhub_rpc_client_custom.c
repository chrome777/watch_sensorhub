#include "sasos.h"
#include "sensor.h"
#include "sensorhub.h"
#include "sensorhub_rpc.h"
#include "sensorhub_rpc_client.h"


/*
    send to ap rpc server without reply
*/
void sensorhub_rpc_client_send_sleep_data(uint32_t data_size, char *data)
{
    rpc_shub_ctrl_info_t buffer_data;
    buffer_data.data = data;
    buffer_data.size = data_size;

    // printf("%s %d data_size %u data %p\n", __func__, __LINE__, data_size, data);
    clean_dcache_range(data, data_size);
    sensorhub_rpc_client_send(SENSORHUB_RPC_SEND_INPUT_DATA_TYPE, &buffer_data, sizeof(buffer_data));
}

/*
    send to ap rpc server with reply
*/
int sensorhub_rpc_client_send_calibration_data(void *data)
{
    int func_ret = -1;
    rpc_shub_calibration_info_t calibration_info = { 0 };

    calibration_info.tag = TAG_MAG;
    memcpy(&calibration_info.cdata, data, sizeof(Sensor_Calibration_Data));
    sensorhub_rpc_client_send_recv(SENSORHUB_RPC_SAVE_COMPASS_CALIBRATION_DATA, &calibration_info, sizeof(rpc_shub_calibration_info_t), &func_ret, sizeof(int));
    return func_ret;
}
