/******************************************************************************/
#ifndef _DEF_BD_HEALTH_H_
#define _DEF_BD_HEALTH_H_

#include "sensor.h"

#ifdef USE_HR_SENSOR_BD1688

extern SensorDevice bd1688_hr;
extern SensorDevice bd1688_offbody;

//////***************define const value**********/////////
#define DUTY_DATA            100
#define BD1688_SLAVE_ADDR    0x39
#define BD1688_TIMER_PERIOD  50
//////*************define data type****************////////

typedef signed char int8_t;
typedef signed short int int16_t;
typedef signed int int32_t;
typedef unsigned char uint8_t;
typedef unsigned short int uint16_t;
typedef unsigned int uint32_t;

typedef int32_t s32;
typedef int16_t s16;
typedef int8_t s8;

typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;

#ifndef bool
#define bool unsigned char
#endif

/* defined by user start. */
extern uint16_t bp_data_up, bp_data_down, bp_difdata;
extern uint8_t gensor_data_count;

extern void Delay_ms(u16 delay_time);
extern void LED_PWM_On(uint8_t duty_data);
extern void LED_PWM_Off(void);
extern uint8_t BD_I2C_Write(uint8_t slave_address, uint8_t cmd_reg, uint8_t data);
extern uint8_t BD_I2C_Read(uint8_t slave_address, uint8_t cmd_reg, uint8_t *state_commu);
/* defined by user end. */

/* called by user start. */
void BD_heartbp_init(void);
uint8_t BD_Sensor_Init(void);
uint8_t BD_Sensor_Start(uint16_t IR_cal_data, uint16_t IR_cal_data2);
uint8_t BD_Sensor_Close(void);
uint8_t BD_Sensor_Data_Read(uint16_t *in_buf);
uint8_t BD_health_dyc_pro(uint8_t cmd_ack, uint8_t gensor_datalength, uint16_t *gensor_data_buf, uint16_t *rxdata_buf, uint32_t *bd_heartbp_buf);
/*
 * for wear check.脱腕检测
 * return, 0:error, 1:wear, 2:offwrist.
 *
 * 省电处理需要代码里做此判断，脱腕了就不做心率、血氧、血压等耗时的测试。
 * bd1688心率没有IR touch中断。通过脱腕算法检测手表是不是离开手腕。脱腕算法耗时20~30ms, 但比心率测试时间少
 * 代码不会周期polling检测脱腕，而是在心率、血氧、血压等耗时的测试开始前执行一下检测。
 *
 * 对比而言，原相的心率虽然有IR中断，但是原相也不能知道手表被纸头盖着或者放在桌面上。也需要脱腕的软件算法。
 *
 * 放在桌面上心率一般是0，前提需要做脱腕校准BD1688_IR_Cal， 对着白纸用整机做的校准
 */
uint8_t BD1688_Wear_Check(uint16_t *out_data, uint16_t wear_ref1, uint16_t wear_ref2);
/*
 * for infrared calibration. 脱腕算法需要的校准。对着白纸整机测试。
 * 必须是整机安装后，在工程模式里做校准。与gensor的光板夹着校准不同。
 * 要求手腕带着手表。不能偶现脱腕; 手表放在桌面，提示为脱腕
 *
 * output: wear_cal_ref1, this is IR_cal_data when BD_Sensor_start(IR_cal_data).
 * output: wear_cal_ref2, for debug.
 * return, 0:error, 1:ok, 2:environment issue.
 */
//uint8_t BD1688_SENSOR_Cal(uint16_t *wear_cal_ref1,uint16_t *wear_cal_ref2);

/*
 * wear check calibration. 心率正常测试的校准。对着白纸整机测试.
 * 正常心率测量，手腕上要求出值。在白纸上或者桌面上要求不出值
 *
 * return, 0:error, 1:success, 2:fail.
 */
uint8_t BD1688_Wear_Check_Cal(uint16_t *wear_cal_ref1, uint16_t *wear_cal_ref2);
uint8_t BD1688_SENSOR_Cal(uint16_t *wear_cal_ref1, uint16_t *wear_cal_ref2, uint16_t *wear_cal_ref3);
/* called by user end. */


/*
 * light leak check. 漏光测试， 整机测试，在工程模式中提供
 * return , 0:error, 1:ok, 2: need calibration, 3: light leak, 4: infrared light issue, 5: environment issue.
 */
uint8_t BD1688_light_leak_Check(uint16_t *c_data1, uint16_t *c_data2);


uint8_t get_start_gsensor_data_to_hr_sensor_flag(void);
void add_gsensor_data_to_hr_ring_buf(char *data, uint8_t size);

#endif
#endif
//\************************END OF FILE***********************\//
