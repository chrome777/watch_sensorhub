/**********************************************************************************************
 * @Copyright(c) 2023, Chengdu vcaresensor Microelectronics Corporation. All rights reserved.
 * @Author: Tse
 * @Date: 2023-09-22 17:39:10
 * @LastEditTime: 2025-11-12 13:58:22
 * @LastEditors: Tse
 * @Description: 
 **********************************************************************************************/
#ifndef __VC921x_DRIVER_CONFIG_H__
#define __VC921x_DRIVER_CONFIG_H__

#define LEAK_PRE_MAX_THRESHOLD    48
#define LEAK_CUR_MIN_THRESHOLD    100

#define IR_PS_AIR_MAX_THRESHOLD   120
#define IR_PS_TOUCH_MIN_THRESHOLD 210

#define BIO_IN                    0

#define VC921x_FIFO_BUFFER_CHECK (0) /* LW-Hisilicon, operation fifo(I2C) error. 1:enable-check */

#define VC921x_LIMIT_I2C_FIFO (0) /* 如果处理器平台的I2C读写fifo有限制，需要将次宏置1，反之写0（处理器端必须支持至少16字节的IIC的连续写） */
#define VC921x_MAX_I2C_SIZE (8) /* 最极端的情况最大会读取96Bytes/128Bytes的FIFO数据，如果无法实现，请设置最大读取的字节数，并且将VC921x_LIMIT_I2C_FIFO置1 */

/* wear default status select */
#define VC921x_WEAR_DFT_NONE (0)
#define VC921x_WEAR_DFT_DROP (1)
#define VC921x_WEAR_DFT_HOLD (2)
/* function enable select */
#define VC921x_FUNC_DISABLE (0)
#define VC921x_FUNC_ENABLE (1)

#define VC921x_FREQUENCY_MAX 20000
#define VC921x_FREQUENCY_MIN 19900
//#define VC921x_CFG_MCU_TICK_FREQUENCY 32768 // counter 32K
extern unsigned short int VC921x_CFG_MCU_TICK_FREQUENCY; /* extern unsigned short int VC921x_CFG_MCU_TICK_FREQUENCY; */
//#define VC921x_CFG_MCU_TICK_MAX 0xffffff    // 24-bit counters
#define VC921x_CFG_MCU_TICK_MAX 0xffffffff    // 32-bit counters
#define VC921x_CFG_CLK_CALC_DEVIATION 3
#define VC921x_CFG_CLK_CALC_GAPTIME 10 // interrupt gap times( 25hz_fifo_irq:20*40~0.4sec; 5hz_fifo_irq: 20*200 ~ 2sec; 1.25hz_fifo_irq: 10*800 ~ 8sec )

#define VC921x_CFG_CLK_CLAC_IRQGAP_EN (VC921x_FUNC_DISABLE)
/* interrupt run check timegap,dont write "(3/4)" !!!  */
/* 25hz(40ms~30ms), 50hz(20ms~15ms), 100hz(10ms~7ms) */
#define VC921x_IRQ_GAP_RATIO 3/4

#define VC921x_CFG_IRQ_BY_TIMER_EN (VC921x_FUNC_DISABLE)
/* notice:ps_freq = ppg_freq/drop_div, and VC921x_PS_WORK_FREQUENCY_CONFIG(0). */
#define VC921x_CFG_DROP_REDUCE_FREQ (VC921x_FUNC_ENABLE) 

#define VC921x_CFG_DEFAULT_PPGGAIN_EN (1) /* 1-最小使用2倍增益, 0-最小使用单倍增益 */

/****************************************************************************
 * Configuration hardware:PD/BIO channl; sport heartrate param;
 ***************************************************************************/
/* (VC921x_SLOT_CHSEL_PD11):setting ppgchx pd0+pd1, (VC921x_SLOT_CHSEL_PD01),setting pd0, (VC921x_SLOT_CHSEL_PD10),setting pd1  vc921x_core_com.h@VC921x_SLOT_CHSEL*/
#define VC921x_CFG_PPG_CHANNL_SELECT	(VC921x_SLOT_CHSEL_PD10)
/* (VC921x_BIO_CHSEL_PD11),setting biochx pd0+pd1, (VC921x_BIO_CHSEL_ETP1),setting extern touch vc921x_core_com.h@VC921x_BIO_CHSEL*/
#define VC921x_CFG_BIO_CHANNL_SELECT	(VC921x_BIO_CHSEL_PD11) 
#define VC921x_CFG_SPORT_HR_OVERSAMPLE (3) /* oversample = 2^N */
#define VC921x_CFG_SPORT_HR_SAMPLETIME (VC921x_SAMPLE_TIM_200US)

/****************************************************************************
 * Configuration wear parameters
 ***************************************************************************/
#define VC921x_CFG_WEAR_DETECTION (VC921x_FUNC_ENABLE)
#define VC921x_CFG_WEAR_DEFAULT_STA (VC921x_WEAR_DFT_HOLD)
#define VC921x_CFG_WEAR_BIO_EN (VC921x_FUNC_DISABLE)
#define VC921x_CFG_WEAR_ALG_EN (VC921x_FUNC_DISABLE)
#define VC921x_CFG_WEAR_ACC_EN (VC921x_FUNC_DISABLE)
#define VC921x_CFG_WEAR_HOLD_CNT (1)
#define VC921x_CFG_WEAR_DROP_CNT (3)
/* sensor serial default wear param */
#define VC921x_CFG_WEAR_BIO_OLD_EN (VC921x_FUNC_ENABLE) /* 使用算法相对的方式计算活体的佩戴状态 */
#define VC921x_WEAR_PARAM_ENVMIN 100 /* 80nA/D */
#define VC921x_WEAR_PARAM_ENVMAX 400
#define VC921x_WEAR_PARAM_PSTH 0xA000     /* 16bit:0xA400~40960 , 8bit:0xA0~160 */
#define VC921x_WEAR_PARAM_PS_DELTA 0x3000 /* 16bit:0x3000~12288 , 8bit:0x30~48 */
#define VC921x_WEAR_PARAM_BIO_DELTA 100   /* bio0/1,建议取测试变化量的45%作为参数设置 */

//#define VC921x_WEAR_PARAM_BIO_ABS_HOLD 200 /* 80% */
//#define VC921x_WEAR_PARAM_BIO_ABS_DROP 160 /* 50% */
extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_HOLD; /* extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_HOLD;  */
extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_DROP; /* extern unsigned short int VC921x_WEAR_PARAM_BIO_ABS_DROP;  */

/* 约定最后的一个slot一定作为红外采样 */
#define VC921x_WEAR_PARAM_PS_CURRENT 0x4A  /*range:0-0x7F */
#define VC921x_WEAR_PARAM_PS_RESISTANCE 13 /*range:0-13 */
#define VC921x_WEAR_PARAM_PS_GAIN 1       /* 2^n */

#define VC921x_CFG_PPGO2_FIX_CUR (1) /* 是否开启血氧模式固定电流 */

#if VC921x_CFG_DEFAULT_PPGGAIN_EN
#define VC921x_PPG_CURT       0x40
#define VC921x_PPG_RESISTANCE 9 /* 9 ~ 4.48M */
#define VC921x_PPG_SPORT_DFTRES  6
#define VC921x_PPG_SPORT_MINCUR  0x40 
/* spo2 ppg cur/res config */
#define VC921x_SPO2_IRS_CURT       0x12
#define VC921x_SPO2_IRS_RESISTANCE 7 /* 7 ~ 2.24M */
#define VC921x_SPO2_RED_CURT       0x20
#define VC921x_SPO2_RED_RESISTANCE 7 /* 7 ~ 2.24M */

#define VC921x_PPG_GAIN       1
/* Set the maximum current parameter in FAT1/FAT2 work_mode */
#define VC921x_FAT_GREEN_MAX_CURT 0x7F /* 0-0x7F */
#define VC921x_FAT_RED_MAX_CURT   0x7F /* 0-0x7F */
#define VC921x_FAT_IR_MAX_CURT    0x7F /* 0-0x7F */
#define VC921x_FAT_RESISTANCE     9   /* 9~4.48M, 11~8.96M */
#define VC921x_FAT_GAIN           1
#else
#define VC921x_PPG_CURT       0x40
#define VC921x_PPG_RESISTANCE 11 /* 11 ~ 4.48M */
#define VC921x_PPG_SPORT_DFTRES  8
#define VC921x_PPG_SPORT_MINCUR  0x50 
/* spo2 ppg cur/res config */
#define VC921x_SPO2_IRS_CURT       0x12
#define VC921x_SPO2_IRS_RESISTANCE 9 /* 9 ~ 2.24M */
#define VC921x_SPO2_RED_CURT       0x20
#define VC921x_SPO2_RED_RESISTANCE 9 /* 9 ~ 2.24M */

#define VC921x_PPG_GAIN       0
/* Set the maximum current parameter in FAT1/FAT2 work_mode */
#define VC921x_FAT_GREEN_MAX_CURT 0x7F /* 0-0x7F */
#define VC921x_FAT_RED_MAX_CURT   0x7F /* 0-0x7F */
#define VC921x_FAT_IR_MAX_CURT    0x7F /* 0-0x7F */
#define VC921x_FAT_RESISTANCE     11   /* 9~4.48M, 11~8.96M */
#define VC921x_FAT_GAIN           0
#endif

/****************************************************************************
 * PPG AUTO ADJUST PARAMETERS
 ***************************************************************************/
#define VC921x_PPG_MIN_DEFT_THVAL (0x6)
#define VC921x_PPG_MAX_DEFT_THVAL (0xA) /*0xA~0xB*/
#define VC921x_PPG_SPO2_MIN_DEFT_THVAL (0x06)
#define VC921x_PPG_SPO2_MAX_DEFT_THVAL (0x0A) /* 0x0A~0x0B */
#define VC921x_ADJ_I_INCREASE 22 // 1.4 << 4 = 22.4//1.4f
#define VC921x_ADJ_I_DECREASE 11 // 0.7 << 4 = 11.2//0.7f
#define VC921x_ADJ_I_STEP_MAX 4
#define VC921x_ADJ_I_STEP_MIN 1
#define VC921x_ADJ_I_STEP_DFT 2 // default step

/* fix 16bit ppg */
#define VC921x_PPG_CONV_BIT4(data) ((data)>>4)

#endif /* __VC921x_DRIVER_CONFIG_H__ */
