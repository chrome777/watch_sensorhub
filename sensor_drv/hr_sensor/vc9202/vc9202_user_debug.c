/*********************************************************************************************************
*               Copyright(c) 2022, vcare Corporation. All rights reserved.
**********************************************************************************************************
* @file     vc9202_user_debug.c
* @brief    example,debug send original data
* @details
* @author
* @date
* @version
*********************************************************************************************************/
#if 0
#include "vc9202_common.h"
#include "vc9202_user.h"

#include "os_timer.h"
#include <simple_ble_service.h>
#include "wristband_global_data.h"
extern RtkWristBandSysType_t RtkWristbandSys;

static unsigned char ble_buf[1024] = { 0 };
static unsigned short int buf_size = 0;
static unsigned short int buf_index = 0;
#define BLE_PACK_SIZE 160
#define TIMER_BLE_GAP 100

/**********************************************************************************************************
 *	对苹果手机APP不能连续接收长段数据，利用软件定时器，进行分包发送
 *	创建软件定时器及数据分包处理
 */
static void send_data_by_ble(unsigned char *pbuf, unsigned short int size)
{
    if (RtkWristbandSys.gap_conn_state == GAP_CONN_STATE_CONNECTED) {
        hr_ble_service_send_v3_notify(RtkWristbandSys.wristband_conn_id, hr_ser_id, pbuf, size);
        DBG_DIRECT("ble_send_buffer_size=%d", size);
    }
}

static int timer_send_data_function(void)
{
    unsigned short int residue_size = 0;

    /*数据发送已经完成 */
    if (buf_index >= buf_size) {
        return 0;
    }
    /*判断剩余数据长度是否还需要分包 */
    residue_size = buf_size - buf_index;
    if (residue_size <= BLE_PACK_SIZE) {
        send_data_by_ble(&ble_buf[buf_index], residue_size);
        return 0;
    }
    else {
        send_data_by_ble(&ble_buf[buf_index], BLE_PACK_SIZE);
        buf_index += BLE_PACK_SIZE;
        return 1;
    }
}

/* 创建软件定时器,如果数据太长通过软件定时器发送 */
#define TIMER_ID 0xf0
static void *debug_send_timer = NULL;
static void debug_send_timer_start(void)
{
    if (debug_send_timer) {
        os_timer_restart(&debug_send_timer, TIMER_BLE_GAP);
    }
}

static void debug_send_timer_stop(void)
{
    if (debug_send_timer) {
        os_timer_stop(&debug_send_timer);
    }
}

static void debug_send_timer_callback(void *p_handle)
{
    if (timer_send_data_function()) {
        /* 定时器继续循环 */
        os_timer_restart(&debug_send_timer, TIMER_BLE_GAP);
    }
    else {
        /* 关闭定时器 */
        debug_send_timer_stop();
    }
}

void vc9202_debug_send_timer_init(void)
{
    if (debug_send_timer == NULL) {
        os_timer_create(&debug_send_timer, "debug_send_timer", TIMER_ID, TIMER_BLE_GAP, false, debug_send_timer_callback);
    }
    os_timer_restart(&debug_send_timer, TIMER_BLE_GAP);
    os_timer_stop(&debug_send_timer);
}

static void debug_orginal_data_send(unsigned short int size)
{
    buf_index = 0;
    buf_size = size;
    if (buf_size <= BLE_PACK_SIZE) {
        send_data_by_ble(ble_buf, size);
    }
    else {
        send_data_by_ble(ble_buf, BLE_PACK_SIZE);
        buf_index += BLE_PACK_SIZE;
        debug_send_timer_start();
    }
}

/**********************************************************************************************************/
#define ORIGINAL_DATA_DEBUG_ENABLE (1)

#if ORIGINAL_DATA_DEBUG_ENABLE

void vc9202_debug_send_heart_rate_data(SamplingDataTypeDef *presult, GsensorTypeDef *paxis, unsigned char heart_rate, unsigned char algo_mode, unsigned char ppgsize)
{
    unsigned short int i = 0;

    for (i = 0; i < ppgsize; i++) {
        ble_buf[i * 16 + 0] = presult->ppg_data[i] >> 8;
        ble_buf[i * 16 + 1] = presult->ppg_data[i] & 0xff;
        ble_buf[i * 16 + 2] = paxis->gsensor_x_axis[i] >> 8;
        ble_buf[i * 16 + 3] = paxis->gsensor_x_axis[i] & 0xff;
        ble_buf[i * 16 + 4] = paxis->gsensor_y_axis[i] >> 8;
        ble_buf[i * 16 + 5] = paxis->gsensor_y_axis[i] & 0xff;
        ble_buf[i * 16 + 6] = paxis->gsensor_z_axis[i] >> 8;
        ble_buf[i * 16 + 7] = paxis->gsensor_z_axis[i] & 0xff;
        ble_buf[i * 16 + 8] = heart_rate;
        ble_buf[i * 16 + 9] = presult->pd_res[0];
        ble_buf[i * 16 + 10] = presult->led_cur[0];
        ble_buf[i * 16 + 11] = presult->env_val[2];
        ble_buf[i * 16 + 12] = presult->pre_val[0];
        ble_buf[i * 16 + 13] = presult->bio_val_o >> 8;
        ble_buf[i * 16 + 14] = presult->bio_val_o & 0xff;
        ble_buf[i * 16 + 15] = presult->aps_val;
    }
    if (ppgsize > 0) {
        debug_orginal_data_send(ppgsize * 16);
    }
}

/****************************************************************************************
 *
 */
void vc9202_debug_send_spo2_data(SamplingDataTypeDef *presult, GsensorTypeDef *paxis, unsigned char spo2_val, unsigned char ppgsize)
{
    unsigned short int i = 0;

    for (i = 0; i < ppgsize; i++) {
        ble_buf[i * 16 + 0] = presult->ppg_data[i * 2] >> 8;
        ble_buf[i * 16 + 1] = presult->ppg_data[i * 2] & 0xff;
        ble_buf[i * 16 + 2] = paxis->gsensor_x_axis[i] >> 8;
        ble_buf[i * 16 + 3] = paxis->gsensor_x_axis[i] & 0xff;
        ble_buf[i * 16 + 4] = paxis->gsensor_y_axis[i] >> 8;
        ble_buf[i * 16 + 5] = paxis->gsensor_y_axis[i] & 0xff;
        ble_buf[i * 16 + 6] = presult->pre_val[0];
        ble_buf[i * 16 + 7] = presult->pre_val[1];
        ble_buf[i * 16 + 8] = presult->ppg_data[i * 2 + 1] >> 8;
        ble_buf[i * 16 + 9] = presult->ppg_data[i * 2 + 1] & 0xff;
        ble_buf[i * 16 + 10] = spo2_val;
        ble_buf[i * 16 + 11] = presult->env_val[2];
        ble_buf[i * 16 + 12] = presult->pd_res[0];
        ble_buf[i * 16 + 13] = presult->led_cur[0];
        ble_buf[i * 16 + 14] = presult->pd_res[1];
        ble_buf[i * 16 + 15] = presult->led_cur[1];
    }
    if (ppgsize > 0) {
        debug_orginal_data_send(ppgsize * 16);
    }
}

#endif
#endif
