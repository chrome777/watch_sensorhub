#ifndef __HX3918_H__
#define __HX3918_H__

#include "hx3918_main.h"
#ifdef USE_HR_SENSOR_HX3918

#include <stdint.h>
#include "hx3918_prox.h"

#ifdef __cplusplus
extern "C" {
#endif

#if !defined(__XQ_NO_HEARTBLOOD__)

//#define DEBUG_PPG_ONLY     // 只用IR 判断佩带和非佩戴, 靠近感应功能关闭, 但是HX3918_PROX.C要合入编译
/********************* alg_swi *********************
HRS_ALG_LIB             心率功能
SPO2_ALG_LIB            血氧功能
HRV_ALG_LIB             HRV功能
CHECK_TOUCH_LIB         纯佩戴功能（非心率血氧模式）
CHECK_LIVING_LIB        纯物体识别功能（非心率血氧模式）
BP_CUSTDOWN_ALG_LIB     血压功能

TIMMER_MODE             定时器模式, 读PPG数据, 默认采用定时器模式
INT_MODE                中断模式, 读PPG数据

DEMO_MI                 demo相关配置, 客户关闭, 在下面else里进行配置
HRS_BLE_APP             DEMO蓝牙控制宏, 客户关闭
SPO2_DATA_CALI          血氧DC补偿模式, 客户关闭
HRS_DEBUG               调试宏, 根据平台定义打印函数
AGC_DEBUG               调试宏, 根据平台定义打印函数
GSEN_40MS_TIMMER        DEMO调试使用, 客户关闭
NEW_GSEN_SCHME          DEMO调试使用, 客户关闭
*/
#define HRS_ALG_LIB
#define SPO2_ALG_LIB
//#define HRV_ALG_LIB
#define CHECK_TOUCH_LIB
//#define CHECK_LIVING_LIB
#define SAR_ALG_LIB
#define BP_CUSTDOWN_ALG_LIB

//**************** read_data_mode ******************//
#define TIMMER_MODE             //timmer read fifo
//#define INT_MODE                //fifo_all_most_full
//#define TYHX_DEMO               // for ty demo
//****************** gsen_cgf *********************//
#define GSENSER_DATA
//#define GSEN_40MS_TIMMER
//#define NEW_GSEN_SCHME

//****************** other_cgf ********************//
#define EVB
//#define TWON3IN1LED
//#define EVB
//#define INT_FLOATING
//#define HRS_BLE_APP
//#define SPO2_DATA_CALI

//***************** vecter_swi ********************//
//#define SPO2_VECTOR
//#define HR_VECTOR
//#define HRV_TESTVEC

//**************** lab_test_mode ******************//
//#define LAB_TEST
//#define LAB_TEST_AGC

//****************** print_swi ********************//
#define TYHX_DEBUG
#define AGC_DEBUG
#define HRS_DEBUG

//**************************************************//

#define USE_PPG_TASK_TIMER              1 //ppg use task timmer read fifo
#define USE_AGC_TASK_TIMER              1 //ppg use task timmer read fifo




#if 0
#define TYHX_LOG(fmt, ...)          printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)
#define TYHX_ERR(fmt, ...)          printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)

#define AGC_LOG(fmt, ...)           printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)
#define DEBUG_PRINTF(fmt, ...)      printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)
#elif 1
#define TYHX_LOG(fmt, ...)
#define TYHX_ERR(fmt, ...)

#define AGC_LOG(fmt, ...)
#define DEBUG_PRINTF(fmt, ...)
#else
#define TYHX_LOG(fmt, ...)          printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)
#define TYHX_ERR(fmt, ...)          printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)

#define AGC_LOG(fmt, ...)           printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)
#define DEBUG_PRINTF(fmt, ...)      printf("%s:"fmt, __FUNCTION__, ##__VA_ARGS__)
#endif


#if defined(DEMO_COMMON)
#define HRS4100_IIC_CLK         30
#define HRS4100_IIC_SDA         0
#define LIS3DH_IIC_CLK          18
#define LIS3DH_IIC_SDA          16
#define EXT_INT_PIN             1
#define GREEN_LED_SLE           1
#define RED_LED_SLE             4
#define IR_LED_SLE              2
#define RED_AGC_OFFSET          12
#define IR_AGC_OFFSET           12
#define GREEN_AGC_OFFSET        8
#define HR_GREEN_AGC_OFFSET     8
#define BIG_SCREEN

#elif defined(TWON3IN1LED)
#define HRS4100_IIC_CLK         30
#define HRS4100_IIC_SDA         0
#define LIS3DH_IIC_CLK          18
#define LIS3DH_IIC_SDA          16
#define EXT_INT_PIN             1
#define GREEN_LED_SLE           2
#define RED_LED_SLE             4
#define IR_LED_SLE              1
#define RED_AGC_OFFSET          12
#define IR_AGC_OFFSET           12
#define GREEN_AGC_OFFSET        8
#define HR_GREEN_AGC_OFFSET     8
#define BIG_SCREEN

#elif defined(DEMO_NEW)
#define HRS4100_IIC_CLK         0
#define HRS4100_IIC_SDA         30
#define LIS3DH_IIC_CLK          18
#define LIS3DH_IIC_SDA          16
#define EXT_INT_PIN             1
#define GREEN_LED_SLE           1
#define RED_LED_SLE             2
#define IR_LED_SLE              4
#define RED_AGC_OFFSET          50
#define IR_AGC_OFFSET           50
#define HR_GREEN_AGC_OFFSET     4
#define BIG_SCREEN

#elif defined(DEMO_BAND)
#define HRS4100_IIC_CLK         4
#define HRS4100_IIC_SDA         3
#define LIS3DH_IIC_CLK          14
#define LIS3DH_IIC_SDA          12
#define EXT_INT_PIN             7
#define GREEN_LED_SLE           0
#define RED_LED_SLE             2
#define IR_LED_SLE              1
#define RED_AGC_OFFSET          64
#define IR_AGC_OFFSET           64
#define GREEN_AGC_OFFSET        8
#define HR_GREEN_AGC_OFFSET     8

#elif defined(DEMO_GT01)
#define HRS4100_IIC_CLK         5
#define HRS4100_IIC_SDA         6
#define LIS3DH_IIC_CLK          14
#define LIS3DH_IIC_SDA          12
#define EXT_INT_PIN             7
#define GREEN_LED_SLE           1
#define RED_LED_SLE             4
#define IR_LED_SLE              2
#define RED_AGC_OFFSET          32
#define IR_AGC_OFFSET           32
#define GREEN_AGC_OFFSET        8
#define BIG_SCREEN

#elif defined(EVB)
#define HRS4100_IIC_CLK         9
#define HRS4100_IIC_SDA         10
#define LIS3DH_IIC_CLK          13
#define LIS3DH_IIC_SDA          14
#define EXT_INT_PIN             11
#define GREEN_LED_SLE           1
#define RED_LED_SLE             4
#define IR_LED_SLE              2
#define RED_AGC_OFFSET          64
#define IR_AGC_OFFSET           64
#define GREEN_AGC_OFFSET        8
#define HR_GREEN_AGC_OFFSET     10

#else
#define HRS4100_IIC_CLK         9
#define HRS4100_IIC_SDA         10
#define LIS3DH_IIC_CLK          13
#define LIS3DH_IIC_SDA          14
#define EXT_INT_PIN             11
#define GREEN_LED_SLE           1
#define RED_LED_SLE             4
#define IR_LED_SLE              2
#define RED_AGC_OFFSET          64
#define IR_AGC_OFFSET           64
#define GREEN_AGC_OFFSET        8
#endif


typedef struct
{
	uint16_t    lastesthrs;
	uint8_t     lastestspo2;
	uint8_t     lastesthrv;
	uint16_t    wearstatus;
	uint32_t    living_data_cnt;
	uint8_t     living_signal_quality;
	uint8_t     living_motion_status;
	int32_t     leak_green;
	int32_t     leak_red;
	int32_t     leak_ir;
	int32_t     card_green;
	int32_t     card_red;
	int32_t     card_ir;
	uint8_t     hrv_tired_value;
	uint8_t     hrv_spirit_pressure;
	uint8_t     hr_living;
	uint32_t    hr_living_qu;
	uint32_t    hr_living_std;
	uint8_t     living_status;              //living_status
} tyhx_hrsresult_t;



typedef enum {
	PPG_INIT,
	PPG_OFF,
	PPG_LED_OFF,
	CAL_INIT,
	CAL_OFF,
	RECAL_INIT
} hx3918_mode_t;


typedef enum {
	SENSOR_OK,
	SENSOR_OP_FAILED
} SENSOR_ERROR_T;


typedef enum {
	HRS_MODE,               //���ʲ���ģʽ
	SPO2_MODE,              //Ѫ������ģʽ
	WEAR_MODE,              //����������ģʽ
	HRV_MODE,               //ѹ�����ģʽ
	LIVING_MODE,
	LAB_TEST_MODE,          //ʵ����ģʽ
	FT_LEAK_LIGHT_MODE,     //����©�����ģʽ
	FT_GRAY_CARD_MODE,      //����ҿ�����ģʽ
	FT_INT_TEST_MODE,
	RRI_MODE,
	NULL_MODE
} WORK_MODE_T;

typedef enum {
	MSG_LIVING_NO_WEAR,
	MSG_LIVING_WEAR
} hx3918_living_wear_msg_code_t;

typedef enum {
	MSG_NO_WEAR,
	MSG_WEAR
} hx3918_wear_msg_code_t;

typedef struct {
	hx3918_living_wear_msg_code_t  wear_status;
	uint32_t           data_cnt;
	uint8_t            signal_quality;
	uint8_t            motion_status;
} hx3918_living_results_t;

typedef struct {
	int32_t p1_noise;
	int32_t p2_noise;
	int32_t p3_noise;
	int32_t p4_noise;
}NOISE_PS_T;

extern uint8_t alg_ram[11 * 1024];
extern int32_t sar_unwear_thres;
extern int32_t sar_wear_thres;


int hx3918_write_reg(uint8_t addr, uint8_t data);
uint8_t hx3918_read_reg(uint8_t addr, uint8_t *data);
int hx3918_read_regs(uint8_t addr, uint8_t *buf, uint8_t length);

void hx3918_ppg_Int_handle(void * p_context);
void agc_timeout_handler(void * p_context);

bool hx3918_chip_check(void);
void read_data_packet(int32_t *ps_data);
void hx3918_ppg_timer_cfg(bool en);
void hx3918_agc_timer_cfg(bool en);
uint16_t hx3918_read_fifo_data(int32_t *buf, uint8_t phase_num, uint8_t sig);
void hx3918_delay(uint32_t ms);
void hx3918_ppg_on(void);
void hx3918_ppg_off(void);
bool hx3918_init(WORK_MODE_T mode);
hx3918_wear_msg_code_t hx3918_wear_check_touch(void);

#ifdef LAB_TEST
void hx3918_lab_test_init(void);
void hx3918_test_alg_cfg(void);
SENSOR_ERROR_T hx3918_lab_test_enable(void);
void hx3918_lab_test_Int_handle(void);
void hx3918_lab_test_read_packet(uint32_t *data_buf);
#endif

int get_hr_sar_switch(void);
int get_hr_living_switch(void);
uint8_t tyhx_hrs_pid(void);
void hx3918_gpioint_cfg(bool en);

void hx3918_agc_Int_handle(void);

#ifdef HRS_ALG_LIB
void hx3918_hrs_ppg_read_data(void *buf);
void hx3918_hrs_ppg_glao_process(void *buf);
#endif

#ifdef SPO2_ALG_LIB
void hx3918_spo2_ppg_read_data(void *buf);
void hx3918_spo2_ppg_glao_process(void *buf);
#endif

#ifdef HRV_ALG_LIB
void hx3918_hrv_ppg_read_data(void *buf);
void hx3918_hrv_ppg_glao_process(void *buf);
#endif

void hx3918_rri_ppg_read_data(void *buf);
void hx3918_rri_ppg_glao_process(void *buf);

void hx3918_wear_ppg_Int_handle(void);

#endif

#ifdef __cplusplus
}
#endif

#endif
#endif
