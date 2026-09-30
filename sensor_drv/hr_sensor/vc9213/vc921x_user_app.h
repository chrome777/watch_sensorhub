/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2023-10-17 09:50:21
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/
#ifndef __VC921x_USER_APP_H__
#define __VC921x_USER_APP_H__

#include "vcare_device_com.h"

#include "sensor.h"

extern SensorDevice vc9213_hr;
extern SensorDevice vc9213_spo2;
extern SensorDevice vc9213_pressure;
extern SensorDevice vc9213_rri;
extern SensorDevice vc9213_offbody;
extern SensorDevice vc9213_leak;
extern SensorDevice vc9213_ir;
extern SensorDevice vc9213_bio;

#define VC9213_SLAVE_ADDR    0x33
#define VC9213_CHIP_ID       0x24
#define VC9213_VERS_ID       0x10

typedef struct {
    void *ppg_data;
    void *gsensor_data;
    unsigned short int gsensor_num;
} Vc921xAlgoDataTypeDef;

void vc921x_usr_get_sample_data(Vc921xAlgoDataTypeDef *data, unsigned char heart_algo_mode, unsigned char spo2_algo_mode);
void vc921x_usr_process_device_handler(Vc921xAlgoDataTypeDef *data);

/* vc921x设备函数接口 */
void vc921x_usr_device_init( InitParamTypeDef *pinitconfig );
void vc921x_usr_get_dev_info(unsigned char *pchip_id, unsigned char *pvers_id, char **drv_name, char **dev_name);
void vc921x_usr_start_work(void);
void vc921x_usr_stop_work(void);
void vc921x_usr_soft_reset(void);
void vc921x_usr_reset_bio_param(void);
int vc921x_usr_get_wear_status(void);
void vc921x_usr_get_event_status_byIRQ(void);
void vc921x_usr_device_handler( unsigned char heart_algo_mode, unsigned char spo2_algo_mode );
void vc921x_usr_check_temperature_abnormal(void);
int vc921x_usr_set_calibration_data(void *data);

/* 获取vc921x设备/如果动态内存则会申请驱动内存，以下为获取的设备API，设备对象中会记录一部分计算参数和结果，用户需要直接使用即可，具体参考头文件"vcare_device_com.h"：
{
    .dev_init = vc921x_usr_device_init,
    .get_dev_info = vc921x_usr_get_dev_info,
    .start_work = vc921x_usr_start_work,
    .stop_work = vc921x_usr_stop_work,
    .soft_reset = vc921x_usr_soft_reset,
    .get_events = NULL,
    .set_slot_enable = NULL,
    .reset_bio_param = vc921x_usr_reset_bio_param,
    .get_wear_status = vc921x_usr_get_wear_status,
    .dev_irq_handler = vc921x_usr_device_handler,
};
*/
vcare_ppg_device_t *get_vc921x_device(void);

#endif // !
