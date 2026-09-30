#include "sasos.h"
#include "sensor.h"
#include "sensorhub.h"
#include "sensorhub_rpc.h"
#include "sensorhub_rpc_client.h"
#include "sensorhub_rpc_server.h"


/*
 *  riscv里，sensorhub_rpc_server.c的rpc server执行的rpc_response_handle,是run在riscv的，也不会出现wait for flag的，它run代码。riscv就不会睡眠。不需要加sasos_pm_block(PM_MODE_WIFI)
 *  shub代码里只有i2c和spi transfer的整个过程，不让riscv睡眠，加了sasos_pm_block(PM_MODE_WIFI)
 *  反之ap_rpc_server.c mcu侧rpc server执行rpc_response_handle中，要访问shub里的数据，所以这个函数里是要求不让riscv shub睡的, ap_vote_shub_wake。
 *
 *  支持rpc收消息中，嵌套rpc发消息：
 *
 *  eg: SENSORHUB_RPC_EXEC_SHUTDOWN:
 *
 *  AP关机： normal或者省电模式watch_lite,
 *   AP发线程           AP收线程rpc response      vcom收线程          |      vcom收线程              shub收线程rpc response          shub发线程
 *  发rpc_call_1 > -------------------------------------------------收到，发event------> rpc_response_handle处理
 *                                                                                        0|--->退掉所有订阅
 *                                                                                        1|--->同步计步数据给ap------> rpc_call_2 发数据,把rpc response task挂起来了
 *              rpc_response_handle处理 --<   收到，发event -----------------------------------------------------------<|
 *                         |--> 回reply2------------------------------------------------------------------------------>  rpc_call_2 结束退出，
 *                                                                                        2|--->回reply1
 *  rpc_call_1 结束退出， <---------------------------------------------------------------<|
 *
 * shub主动同步数据给AP的原则：
 * 以SENSORHUB_RPC_EXEC_SHUTDOWN关机前需要同步数据为例
 * 1，退掉所有订阅
 * 2. 同步计步数值到AP
 * 3. 停掉睡眠，同步睡眠数据到AP
 * 4. 同步心率，血氧，健康相关的等全天数据给AP
 */
int sensorhub_rpc_response_handle_custom(uint32_t func_id, const void *req_data, size_t size, reply_data_t *reply_data)
{
    rpc_shub_common_info_t *common_info = NULL;
    /* maxim response data size (128 - sizeof(rpc_reply_t))*/
    rpc_shub_reply_data_t *rsp_data = (rpc_shub_reply_data_t *)(reply_data->data);

    rpc_shub_ctrl_info_t *ctrl_info = NULL;

    switch (func_id) {
        case SENSORHUB_RPC_SYNC_SPORT_STATUS:
            common_info = (rpc_shub_common_info_t *)req_data;
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_INFO, "rpc sync status = %d", common_info->status);
            break;
        case SENSORHUB_RPC_REQUEST_SUPPORT_MODE:
            ctrl_info = (rpc_shub_ctrl_info_t *)req_data;
            rsp_data->common_info.status = 1;
            rsp_data->common_info.func_ret = 0;
            reply_data->size = sizeof(rpc_shub_reply_data_t);
            break;
        default:
            SENSOR_LOG_PRINT(SENSOR_LOG_LEVEL_ERROR, "%s undefined func id = %d", __func__, func_id);
            rsp_data->func_ret = -1;
            reply_data->size = sizeof(int);
            break;
    }

    return 0;
}

/*

*/
void sensorhub_rpc_request_shutdown_custom(void) {
    /* stop algo and sync data */
}
