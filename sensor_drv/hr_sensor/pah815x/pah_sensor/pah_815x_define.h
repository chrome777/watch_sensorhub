#pragma once
/**
 * Copyright (c) 2020-2021 PixArt Imaging Inc.
 * All Rights Reserved.
 * Confidential and Proprietary - PixArt Imaging Inc.
 **/

#include "pah_util.h"

/*============================================================================ */
/* Preprocessor */
/*============================================================================ */
#if defined(__CC_ARM)
#pragma anon_unions
#endif

/*============================================================================ */
/* Definition */
/*============================================================================ */
#define PAH_815X_DEFAULT_I2C_SLAVE_ADDR (0x15)   /* I2C 7-bit ID */

#define PAH_815X_PRODUCT_ID     (0x8151)

#define PAH_815X_DEFAULT_PPG_WATERMARK  (20)
#define PAH_815X_DEFAULT_CAP_WATERMARK  (10)

#define PAH_815X_FIFO_SIZE              (1584)
#define PAH_815X_DEFAULT_PPG_DATA_SIZE  (4)
#define PAH_815X_MAX_PPG_CH_NUM         (4)

#define PAH_815X_MAX_DRIVES_NUM (4)

#define PAH_815X_ENABLE     (true)
#define PAH_815X_DISABLE    (false)

typedef enum {
    PAH_815X_PPG_CH_A,
    PAH_815X_PPG_CH_B,
    PAH_815X_PPG_CH_C,
    PAH_815X_PPG_CH_D,
    PAH_815X_PPG_CH_NUM,
} pah_815x_ppg_ch;

typedef enum {
    PAH831X_PPG_PS_REG__B1_0X08,
    PAH831X_PPG_PS_REG__B1_0X09,
    PAH831X_PPG_PS_REG__B1_0X0B,
    PAH831X_PPG_PS_REG__B1_0X10,
    PAH831X_PPG_PS_REG__B2_0X48,
    PAH831X_PPG_PS_REG__B2_0X49,
    PAH831X_PPG_PS_REG__B2_0X4B,
    PAH831X_PPG_PS_REG__B2_0X4D,
    PAH831X_PPG_PS_REG__B2_0X53,
    PAH831X_PPG_PS_REG__B2_0X54,
    PAH831X_PPG_PS_REG__B2_0X56,
    PAH831X_PPG_PS_REG__B2_0X58,
    PAH831X_PPG_PS_REG__B2_0X5E,
    PAH831X_PPG_PS_REG__B2_0X5F,
    PAH831X_PPG_PS_REG__B2_0X61,
    PAH831X_PPG_PS_REG__B2_0X63,

    PAH831X_PPG_PS_REG__NUM,
} pah_815x_ppg_ps_reg;

/**
 * H: Header
 * D: Delta
 * C: Cordic
 * R: Ref
 * P: Comp
 **/
typedef enum {
    PAH_815X_CAP_FORMAT__NONE,
    PAH_815X_CAP_FORMAT__HCCCC,
    PAH_815X_CAP_FORMAT__HDDDD,
    PAH_815X_CAP_FORMAT__HCDCDCDCD,
    PAH_815X_CAP_FORMAT__HRPD,
    PAH_815X_CAP_FORMAT__HCCCCRPD,
} pah_815x_cap_format;

typedef union {
    struct {
        uint32_t ppg_data_ready : 1;
        uint32_t ir_touch_detect : 1;
        uint32_t ir_notouch_detect : 1;
        uint32_t ir_touch_status : 1;
        uint32_t cap_touch_detect : 1;
        uint32_t cap_notouch_detect : 1;
        uint32_t cap_touch_status : 1;
        uint32_t has_int_req_2 : 1;

        uint32_t ppg_fifo_overflow : 1;
        uint32_t ir_fifo_overflow : 1;
        uint32_t cap_fifo_overflow : 1;
        uint32_t ir_data_ready : 1;
        uint32_t cap_data_ready : 1;
    };
    uint8_t data[2];
    uint16_t value;
} pah_815x_int_status;

typedef struct {
    uint16_t cordic[PAH_815X_MAX_DRIVES_NUM];
    int16_t delta[PAH_815X_MAX_DRIVES_NUM];
    uint16_t ref;
    uint16_t comp;
    uint8_t header;
} pah_815x_cap_data;

#define PAH_815X_HAS_PPG_INT(int_status)        (int_status.ppg_data_ready)
#define PAH_815X_HAS_IR_INT(int_status)         (int_status.ir_data_ready)
#define PAH_815X_HAS_CAP_INT(int_status)        (int_status.cap_data_ready)
#define PAH_815X_HAS_IR_TOUCH_INT(int_status)   (int_status.ir_touch_detect || int_status.ir_notouch_detect)
#define PAH_815X_HAS_CAP_TOUCH_INT(int_status)  (int_status.cap_touch_detect || int_status.cap_notouch_detect)
#define PAH_815X_HAS_TOUCH_INT(int_status)      (PAH_815X_HAS_IR_TOUCH_INT(int_status) || PAH_815X_HAS_CAP_TOUCH_INT(int_status))
#define PAH_815X_FIFO_IS_OVERFLOW(int_status)   ((int_status.data[1] & 0x07) > 0)

/*============================================================================ */
/* Register address */
/*============================================================================ */
/**
 *
 * [SIZE]: the number of bytes
 * [POS]: start bit position of a byte
 * [LEN]: the number of bits
 * [MSK]: mask from POS with LEN
 *
 **/

/* Bank switch */
#define PAH_815X_REG_SWITCH_BANK                (0x7F)

/* Bank 1 */
#define PAH_815X_REG_B1_CH_D_MAX_EXPOTIME_1     (0x08)
#define PAH_815X_REG_B1_CH_D_MAX_EXPOTIME_2     (0x09)
#define PAH_815X_REG_B1_CH_D_MAX_EXPOTIME_3     (0x0A)
#define PAH_815X_REG_B1_LED_DAC_MAX_D           (0x0B)
#define PAH_815X_REG_B1_LED_D                   (0x0C)
#define PAH_815X_REG_B1_CH_D_FRAME_PERIOD_L     (0x0D)
#define PAH_815X_REG_B1_CH_D_FRAME_PERIOD_H     (0x0E)
#define PAH_815X_REG_B1_CH_D_FRAME_NUM          (0x0F)
#define PAH_815X_REG_B1_CH_D_AE                 (0x10)
#define PAH_815X_REG_B1_CH_D                    (0x11)
#define PAH_815X_REG_B1_CH_T_FRAME_PERIOD_L     (0x15)
#define PAH_815X_REG_B1_CH_T_FRAME_PERIOD_H     (0x16)
#define PAH_815X_REG_B1_IR_TOUCH_TH_1           (0x17)
#define PAH_815X_REG_B1_IR_TOUCH_TH_2           (0x18)
#define PAH_815X_REG_B1_IR_TOUCH_TH_3           (0x19)
#define PAH_815X_REG_B1_IR_NOTOUCH_TH_1         (0x1A)
#define PAH_815X_REG_B1_IR_NOTOUCH_TH_2         (0x1B)
#define PAH_815X_REG_B1_IR_NOTOUCH_TH_3         (0x1C)
#define PAH_815X_REG_B1_IR_TOUCH_PIXEL_L        (0x13)
#define PAH_815X_REG_B1_IR_TOUCH_PIXEL_H        (0x14)
#define PAH_815X_REG_B1_INT_SHAPE               (0x25)

/* Bank 2 */
#define PAH_815X_REG_B2_PRODUCT_ID              (0x00)
#define PAH_815X_REG_B2_TOUCH_FLAG              (0x03)
#define PAH_815X_REG_B2_IR_TOUCH_VALUE          (0x04)
#define PAH_815X_REG_B2_EXPO_A                  (0x17)
#define PAH_815X_REG_B2_EXPO_B                  (0x1A)
#define PAH_815X_REG_B2_EXPO_C                  (0x1D)
#define PAH_815X_REG_B2_EXPO_D                  (0x20)
#define PAH_815X_REG_B2_LED_DAC_A               (0x23)
#define PAH_815X_REG_B2_LED_DAC_B               (0x24)
#define PAH_815X_REG_B2_LED_DAC_C               (0x25)
#define PAH_815X_REG_B2_LED_DAC_D               (0x26)
#define PAH_815X_REG_B2_INT_MASK_1              (0x2E)
#define PAH_815X_REG_B2_CAP_RAW_DATA_SELECT     (0x2F)
#define PAH_815X_REG_B2_IR_FIFO_MODE            (0x29)
#define PAH_815X_REG_B2_CAP                     (0x30)
#define PAH_815X_REG_B2_CAP_REPORT_NUM_L        (0x32)
#define PAH_815X_REG_B2_CAP_REPORT_NUM_H        (0x33)
#define PAH_815X_REG_B2_CAP_RAW_DATA            (0x34)
#define PAH_815X_REG_B2_CAP_FIFO_DATA           (0x35)
#define PAH_815X_REG_B2_CAP_FIFO_NUM_L          (0x37)
#define PAH_815X_REG_B2_CAP_FIFO_NUM_H          (0x38)
#define PAH_815X_REG_B2_FIFO_CLEAR              (0x39)
#define PAH_815X_REG_B2_INT_REQ_1               (0x3A)
#define PAH_815X_REG_B2_INT_REQ_2               (0x3B)
#define PAH_815X_REG_B2_FIFO_CS                 (0x3C)
#define PAH_815X_REG_B2_MASK_INT_2              (0x3D)
#define PAH_815X_REG_B2_INT_MODE                (0x3F)
#define PAH_815X_REG_B2_MANUAL_CLK              (0x40)
#define PAH_815X_REG_B2_PPG_REPORT_NUM_L        (0x41)
#define PAH_815X_REG_B2_PPG_REPORT_NUM_H        (0x42)
#define PAH_815X_REG_B2_PPG_FIFO_NUM            (0x43)
#define PAH_815X_REG_B2_CH_A_MAX_EXPOTIME_1     (0x48)
#define PAH_815X_REG_B2_CH_A_MAX_EXPOTIME_2     (0x49)
#define PAH_815X_REG_B2_CH_A_MAX_EXPOTIME_3     (0x4A)
#define PAH_815X_REG_B2_LED_DAC_MAX_A           (0x4B)
#define PAH_815X_REG_B2_LED_A                   (0x4C)
#define PAH_815X_REG_B2_CH_A_AE                 (0x4D)
#define PAH_815X_REG_B2_CH_A_FRAME_PERIOD_L     (0x4E)
#define PAH_815X_REG_B2_CH_A_FRAME_PERIOD_H     (0x4F)
#define PAH_815X_REG_B2_CH_A                    (0x51)
#define PAH_815X_REG_B2_CH_B_MAX_EXPOTIME_1     (0x53)
#define PAH_815X_REG_B2_CH_B_MAX_EXPOTIME_2     (0x54)
#define PAH_815X_REG_B2_CH_B_MAX_EXPOTIME_3     (0x55)
#define PAH_815X_REG_B2_CH_B                    (0x5C)
#define PAH_815X_REG_B2_LED_DAC_MAX_B           (0x56)
#define PAH_815X_REG_B2_LED_B                   (0x57)
#define PAH_815X_REG_B2_CH_B_AE                 (0x58)
#define PAH_815X_REG_B2_CH_B_FRAME_PERIOD_L     (0x59)
#define PAH_815X_REG_B2_CH_B_FRAME_PERIOD_H     (0x5A)
#define PAH_815X_REG_B2_CH_C_MAX_EXPOTIME_1     (0x5E)
#define PAH_815X_REG_B2_CH_C_MAX_EXPOTIME_2     (0x5F)
#define PAH_815X_REG_B2_CH_C_MAX_EXPOTIME_3     (0x60)
#define PAH_815X_REG_B2_LED_DAC_MAX_C           (0x61)
#define PAH_815X_REG_B2_LED_C                   (0x62)
#define PAH_815X_REG_B2_CH_C_AE                 (0x63)
#define PAH_815X_REG_B2_CH_C_FRAME_PERIOD_L     (0x64)
#define PAH_815X_REG_B2_CH_C_FRAME_PERIOD_H     (0x65)
#define PAH_815X_REG_B2_CH_C                    (0x67)
#define PAH_815X_REG_B2_CH_T                    (0x6C)
#define PAH_815X_REG_B2_CH_T_EXPOTIME           (0x6D)
#define PAH_815X_REG_B2_CH_T_LEDDAC             (0x6E)
#define PAH_815X_REG_B2_LED_T                   (0x6F)
#define PAH_815X_REG_B2_CH_T_RPT_DIVIDER        (0x70)
#define PAH_815X_REG_B2_CH_T_ADC_OSR            (0x72)
#define PAH_815X_REG_B2_RPT_DIVIDER_L           (0x73)
#define PAH_815X_REG_B2_RPT_DIVIDER_H           (0x74)
#define PAH_815X_REG_B2_WR_DATA_TURN            (0x75)
#define PAH_815X_REG_B2_ON_OFF                  (0x76)
#define PAH_815X_REG_B2_PPG_FIFO_DATA           (0x7B)
#define PAH_815X_REG_B2_RPTTIMER_ENABLE         (0x7C)
#define PAH_815X_REG_B2_UPDATE_FLAG             (0x7D)

/* Bank 4 */
#define PAH_815X_REG_B4_GPIO_0_MODE             (0x11)
#define PAH_815X_REG_B4_GPIO_1_MODE             (0x12)
#define PAH_815X_REG_B4_GPIO_2_MODE             (0x13)
#define PAH_815X_REG_B4_GPIO_3_MODE             (0x14)
#define PAH_815X_REG_B4_GPIO_IOEB               (0x15)
#define PAH_815X_REG_B4_CAP_SOFT_RESET          (0x62)
#define PAH_815X_REG_B4_GLOBAL_RESET            (0x64)
#define PAH_815X_REG_B4_POWERDN_MODE            (0x69)

/* Bank 7 */
#define PAH_815X_REG_B7_NUM_DRIVES              (0x04)
#define PAH_815X_REG_B7_IPGA_CTRL               (0x3D)
#define PAH_815X_REG_B7_BANDGAP_LEVEL           (0x3E)

/* Bank 9 */
#define PAH_815X_REG_B9_CGS_LPF                 (0x04)
#define PAH_815X_REG_B9_CGS_LPF_NULL            (0x05)
#define PAH_815X_REG_B9_CGS_MARGIN              (0x0A)
#define PAH_815X_REG_B9_CGS_NULL_MARGIN         (0x0B)
#define PAH_815X_REG_B9_CORDIC_NOISE_ORDER      (0x0E)
#define PAH_815X_REG_B9_CORDIC_NOISE_TH         (0x0F)
#define PAH_815X_REG_B9_LLOB_MODE               (0x10)
#define PAH_815X_REG_B9_FREQ_CHANGE_MODE        (0x11)
#define PAH_815X_REG_B9_IIR_FACTOR              (0x14)
#define PAH_815X_REG_B9_LLOB_REF_CELL           (0x15)
#define PAH_815X_REG_B9_CAP_TOUCH_TH_L          (0x16)
#define PAH_815X_REG_B9_CAP_TOUCH_TH_H          (0x17)
#define PAH_815X_REG_B9_CAP_NOTOUCH_TH_L        (0x18)
#define PAH_815X_REG_B9_CAP_NOTOUCH_TH_H        (0x19)
#define PAH_815X_REG_B9_SLOW_FPS_DIVIDER        (0x26)
#define PAH_815X_REG_B9_NOISE_AVOIDANCE         (0x54)
#define PAH_815X_REG_B9_CORDIC_UPDATE_PERIOD_L  (0x55)
#define PAH_815X_REG_B9_CORDIC_UPDATE_PERIOD_H  (0x56)
#define PAH_815X_REG_B9_FREQ_HOPPING_NOISE_TH   (0x57)

/*============================================================================ */
/* Register value */
/*============================================================================ */
/* Common */
#define PAH_815X_CH_X_ENABLE__POS           (0)
#define PAH_815X_CH_X_ENABLE__LEN           (1)
#define PAH_815X_CH_X_ENABLE__MSK           (0x01)
#define PAH_815X_CH_X_FIFO_WRITE__POS       (1)
#define PAH_815X_CH_X_FIFO_WRITE__LEN       (1)
#define PAH_815X_CH_X_FIFO_WRITE__MSK       (0x02)

/* Bank switch */
#define PAH_815X_SWITCH_BANK__ADDR          PAH_815X_REG_SWITCH_BANK
#define PAH_815X_SWITCH_BANK__1             (0x01)
#define PAH_815X_SWITCH_BANK__2             (0x02)
#define PAH_815X_SWITCH_BANK__4             (0x04)
#define PAH_815X_SWITCH_BANK__7             (0x07)
#define PAH_815X_SWITCH_BANK__9             (0x09)

/* Bank 1 */
#define PAH_815X_B1_CH_D_MAX_EXPOTIME_1__ADDR       PAH_815X_REG_B1_CH_D_MAX_EXPOTIME_1
#define PAH_815X_B1_CH_D_MAX_EXPOTIME_1__DEFAULT    (0x00)

#define PAH_815X_B1_CH_D_MAX_EXPOTIME_2__ADDR       PAH_815X_REG_B1_CH_D_MAX_EXPOTIME_2
#define PAH_815X_B1_CH_D_MAX_EXPOTIME_2__DEFAULT    (0x01)

#define PAH_815X_B1_LED_DAC_MAX_D__ADDR     PAH_815X_REG_B1_LED_DAC_MAX_D
#define PAH_815X_B1_LED_DAC_MAX_D__DEFAULT  (0x1F)

#define PAH_815X_B1_LED_D_CTRL__ADDR        PAH_815X_REG_B1_LED_D
#define PAH_815X_B1_LED_D_CTRL__POS         (0)
#define PAH_815X_B1_LED_D_CTRL__LEN         (4)
#define PAH_815X_B1_LED_D_CTRL__MSK         (0x0F)

#define PAH_815X_B1_CH_D_AE__ADDR           PAH_815X_REG_B1_CH_D_AE
#define PAH_815X_B1_CH_D_AE__DEFAULT        (0x03)

#define PAH_815X_B1_CH_D__ADDR              PAH_815X_REG_B1_CH_D
#define PAH_815X_B1_CH_D_ENABLE__ADDR       PAH_815X_REG_B1_CH_D
#define PAH_815X_B1_CH_D_ENABLE__POS        PAH_815X_CH_X_ENABLE__POS
#define PAH_815X_B1_CH_D_ENABLE__LEN        PAH_815X_CH_X_ENABLE__LEN
#define PAH_815X_B1_CH_D_ENABLE__MSK        PAH_815X_CH_X_ENABLE__MSK
#define PAH_815X_B1_CH_D_FIFO_WRITE__ADDR   PAH_815X_REG_B1_CH_D
#define PAH_815X_B1_CH_D_FIFO_WRITE__POS    PAH_815X_CH_X_FIFO_WRITE__POS
#define PAH_815X_B1_CH_D_FIFO_WRITE__LEN    PAH_815X_CH_X_FIFO_WRITE__LEN
#define PAH_815X_B1_CH_D_FIFO_WRITE__MSK    PAH_815X_CH_X_FIFO_WRITE__MSK

#define PAH_815X_B1_CH_T_FRAME_PERIOD__ADDR     PAH_815X_REG_B1_CH_T_FRAME_PERIOD_L
#define PAH_815X_B1_CH_T_FRAME_PERIOD__L__ADDR  PAH_815X_REG_B1_CH_T_FRAME_PERIOD_L
#define PAH_815X_B1_CH_T_FRAME_PERIOD__L__POS   (0)
#define PAH_815X_B1_CH_T_FRAME_PERIOD__L__LEN   (8)
#define PAH_815X_B1_CH_T_FRAME_PERIOD__L__MSK   (0xFF)
#define PAH_815X_B1_CH_T_FRAME_PERIOD__H__ADDR  PAH_815X_REG_B1_CH_T_FRAME_PERIOD_H
#define PAH_815X_B1_CH_T_FRAME_PERIOD__H__POS   (0)
#define PAH_815X_B1_CH_T_FRAME_PERIOD__H__LEN   (5)
#define PAH_815X_B1_CH_T_FRAME_PERIOD__H__MSK   (0x1F)
#define PAH_815X_B1_CH_T_DUMMY__ADDR            PAH_815X_REG_B1_CH_T_FRAME_PERIOD_H
#define PAH_815X_B1_CH_T_DUMMY__POS             (5)
#define PAH_815X_B1_CH_T_DUMMY__LEN             (1)
#define PAH_815X_B1_CH_T_DUMMY__MSK             (0x20)
#define PAH_815X_B1_CLEAR_TOUCH_COUNTER__ADDR   PAH_815X_REG_B1_CH_T_FRAME_PERIOD_H
#define PAH_815X_B1_CLEAR_TOUCH_COUNTER__POS    (6)
#define PAH_815X_B1_CLEAR_TOUCH_COUNTER__LEN    (1)
#define PAH_815X_B1_CLEAR_TOUCH_COUNTER__MSK    (0x40)
#define PAH_815X_B1_CLEAR_TOUCH_COUNTER__CLEAR  (1)
#define PAH_815X_B1_CLEAR_TOUCH_COUNTER__RESET  (0)

#define PAH_815X_B1_INT_SHAPE__ADDR                 PAH_815X_REG_B1_INT_SHAPE
#define PAH_815X_B1_INT_SHAPE_POLARITY__ADDR        PAH_815X_REG_B1_INT_SHAPE
#define PAH_815X_B1_INT_SHAPE_POLARITY__POS         (0)
#define PAH_815X_B1_INT_SHAPE_POLARITY__LEN         (1)
#define PAH_815X_B1_INT_SHAPE_POLARITY__MSK         (0x01)
#define PAH_815X_B1_INT_SHAPE_PULSETYPE__ADDR       PAH_815X_REG_B1_INT_SHAPE
#define PAH_815X_B1_INT_SHAPE_PULSETYPE__POS        (1)
#define PAH_815X_B1_INT_SHAPE_PULSETYPE__LEN        (1)
#define PAH_815X_B1_INT_SHAPE_PULSETYPE__MSK        (0x02)
#define PAH_815X_B1_INT_SHAPE_PULSELENGTH__ADDR     PAH_815X_REG_B1_INT_SHAPE
#define PAH_815X_B1_INT_SHAPE_PULSELENGTH__POS      (2)
#define PAH_815X_B1_INT_SHAPE_PULSELENGTH__LEN      (4)
#define PAH_815X_B1_INT_SHAPE_PULSELENGTH__MSK      (0x3C)

/* Bank 2 */
#define PAH_815X_B2_PRODUCT_ID__ADDR        PAH_815X_REG_B2_PRODUCT_ID
#define PAH_815X_B2_PRODUCT_ID__SIZE        (2)

#define PAH_815X_B2_TOUCH_FLAG__ADDR        PAH_815X_REG_B2_TOUCH_FLAG
#define PAH_815X_B2_TOUCH_FLAG__POS         (0)
#define PAH_815X_B2_TOUCH_FLAG__LEN         (1)
#define PAH_815X_B2_TOUCH_FLAG__MSK         (0x01)

#define PAH_815X_B2_IR_TOUCH_VALUE__ADDR    PAH_815X_REG_B2_IR_TOUCH_VALUE
#define PAH_815X_B2_IR_TOUCH_VALUE__SIZE    (2)

#define PAH_815X_B2_EXPO_A__ADDR            PAH_815X_REG_B2_EXPO_A
#define PAH_815X_B2_EXPO_A__SIZE            (3)
#define PAH_815X_B2_EXPO_B__ADDR            PAH_815X_REG_B2_EXPO_B
#define PAH_815X_B2_EXPO_B__SIZE            (3)
#define PAH_815X_B2_EXPO_C__ADDR            PAH_815X_REG_B2_EXPO_C
#define PAH_815X_B2_EXPO_C__SIZE            (3)
#define PAH_815X_B2_EXPO_D__ADDR            PAH_815X_REG_B2_EXPO_D
#define PAH_815X_B2_EXPO_D__SIZE            (3)

#define PAH_815X_B2_INT_MASK_1__ADDR                        PAH_815X_REG_B2_INT_MASK_1
#define PAH_815X_B2_INT_MASK_1__DEFAULT                     (0x00)
#define PAH_815X_B2_INT_MASK_1__IR_FIFO_OVERFLOW_POS        (0)
#define PAH_815X_B2_INT_MASK_1__CAP_FIFO_OVERFLOW_POS       (1)
#define PAH_815X_B2_INT_MASK_1__IR_FIFO_DATA_READY_POS      (2)
#define PAH_815X_B2_INT_MASK_1__CAP_FIFO_DATA_READY_POS     (3)
#define PAH_815X_B2_INT_MASK_1__IR_TOUCH_DETECT_POS         (4)
#define PAH_815X_B2_INT_MASK_1__IR_NOTOUCH_DETECT_POS       (5)
#define PAH_815X_B2_INT_MASK_1__CAP_TOUCH_DETECT_POS        (6)
#define PAH_815X_B2_INT_MASK_1__CAP_NOTOUCH_DETECT_POS      (7)

#define PAH_815X_B2_CAP_RAW_DATA_SELECT__ADDR   PAH_815X_REG_B2_CAP_RAW_DATA_SELECT

#define PAH_815X_B2_CAP_ENABLE__ADDR            PAH_815X_REG_B2_CAP
#define PAH_815X_B2_CAP_ENABLE__POS             (0)
#define PAH_815X_B2_CAP_ENABLE__LEN             (1)
#define PAH_815X_B2_CAP_ENABLE__MSK             (0x01)
#define PAH_815X_B2_CAP_MODE__ADDR              PAH_815X_REG_B2_CAP
#define PAH_815X_B2_CAP_MODE__POS               (1)
#define PAH_815X_B2_CAP_MODE__LEN               (2)
#define PAH_815X_B2_CAP_MODE__MSK               (0x06)
#define PAH_815X_B2_CAP_FORMAT__ADDR            PAH_815X_REG_B2_CAP
#define PAH_815X_B2_CAP_FORMAT__POS             (3)
#define PAH_815X_B2_CAP_FORMAT__LEN             (2)
#define PAH_815X_B2_CAP_FORMAT__MSK             (0x18)
#define PAH_815X_B2_CAP_FORMAT__CORDIC          (0x01)
#define PAH_815X_B2_CAP_FORMAT__DELTA           (0x02)
#define PAH_815X_B2_CAP_FORMAT__CORDIC_DELTA    (0x03)

#define PAH_815X_B2_CAP_REPORT_NUM__ADDR        PAH_815X_REG_B2_CAP_REPORT_NUM_L
#define PAH_815X_B2_CAP_REPORT_NUM__SIZE        (2)
#define PAH_815X_B2_CAP_REPORT_NUM__L__ADDR     PAH_815X_REG_B2_CAP_REPORT_NUM_L
#define PAH_815X_B2_CAP_REPORT_NUM__L__LEN      (8)
#define PAH_815X_B2_CAP_REPORT_NUM__H__ADDR     PAH_815X_REG_B2_CAP_REPORT_NUM_H
#define PAH_815X_B2_CAP_REPORT_NUM__H__POS      (0)
#define PAH_815X_B2_CAP_REPORT_NUM__H__LEN      (2)
#define PAH_815X_B2_CAP_REPORT_NUM__H__MSK      (0x03)

#define PAH_815X_B2_CAP_RAW_DATA__ADDR          PAH_815X_REG_B2_CAP_RAW_DATA
#define PAH_815X_B2_CAP_RAW_DATA__SIZE          (6)
#define PAH_815X_B2_CAP_RAW_DATA__REF_SIZE      (2)
#define PAH_815X_B2_CAP_RAW_DATA__COMP_SIZE     (2)
#define PAH_815X_B2_CAP_RAW_DATA__DELTA_SIZE    (2)

#define PAH_815X_B2_CAP_FIFO_DATA__ADDR         PAH_815X_REG_B2_CAP_FIFO_DATA
#define PAH_815X_B2_CAP_FIFO_DATA__HEADER_SIZE  (1)
#define PAH_815X_B2_CAP_FIFO_DATA__CORDIC_SIZE  (2)
#define PAH_815X_B2_CAP_FIFO_DATA__DELTA_SIZE   (2)
#define PAH_815X_B2_CAP_FIFO_DATA__REF_SIZE     (2)
#define PAH_815X_B2_CAP_FIFO_DATA__COMP_SIZE    (2)

#define PAH_815X_B2_CAP_FIFO_NUM__ADDR          PAH_815X_REG_B2_CAP_FIFO_NUM_L
#define PAH_815X_B2_CAP_FIFO_NUM__SIZE          (2)
#define PAH_815X_B2_CAP_FIFO_NUM__L__ADDR       PAH_815X_REG_B2_CAP_FIFO_NUM_L
#define PAH_815X_B2_CAP_FIFO_NUM__L__POS        (0)
#define PAH_815X_B2_CAP_FIFO_NUM__L__LEN        (8)
#define PAH_815X_B2_CAP_FIFO_NUM__L__MSK        (0xFF)
#define PAH_815X_B2_CAP_FIFO_NUM__H__ADDR       PAH_815X_REG_B2_CAP_FIFO_NUM_H
#define PAH_815X_B2_CAP_FIFO_NUM__H__POS        (0)
#define PAH_815X_B2_CAP_FIFO_NUM__H__LEN        (2)
#define PAH_815X_B2_CAP_FIFO_NUM__H__MSK        (0x03)

#define PAH_815X_B2_FIFO_CLEAR__ADDR            PAH_815X_REG_B2_FIFO_CLEAR
#define PAH_815X_B2_FIFO_CLEAR__SET             (0x03)
#define PAH_815X_B2_FIFO_CLEAR__RESET           (0x00)
#define PAH_815X_B2_FIFO_CLEAR_PPG__ADDR        PAH_815X_REG_B2_FIFO_CLEAR
#define PAH_815X_B2_FIFO_CLEAR_PPG__POS         (0)
#define PAH_815X_B2_FIFO_CLEAR_PPG__LEN         (1)
#define PAH_815X_B2_FIFO_CLEAR_PPG__MSK         (0x01)
#define PAH_815X_B2_FIFO_CLEAR_IR__ADDR         PAH_815X_REG_B2_FIFO_CLEAR
#define PAH_815X_B2_FIFO_CLEAR_IR__POS          (1)
#define PAH_815X_B2_FIFO_CLEAR_IR__LEN          (1)
#define PAH_815X_B2_FIFO_CLEAR_IR__MSK          (0x02)
#define PAH_815X_B2_FIFO_CLEAR_CAP__ADDR        PAH_815X_REG_B2_FIFO_CLEAR
#define PAH_815X_B2_FIFO_CLEAR_CAP__POS         (2)
#define PAH_815X_B2_FIFO_CLEAR_CAP__LEN         (1)
#define PAH_815X_B2_FIFO_CLEAR_CAP__MSK         (0x04)

#define PAH_815X_B2_INT_REQ_1__ADDR                     PAH_815X_REG_B2_INT_REQ_1
#define PAH_815X_B2_INT_REQ_1__POS                      (0)
#define PAH_815X_B2_INT_REQ_1__LEN                      (8)
#define PAH_815X_B2_INT_REQ_1__MSK                      (0xFF)
#define PAH_815X_B2_INT_REQ_1__PPG_DATA_READY__POS      (0)
#define PAH_815X_B2_INT_REQ_1__IR_TOUCH_DETECT__POS     (1)
#define PAH_815X_B2_INT_REQ_1__IR_NOTOUCH_DETECT__POS   (2)
#define PAH_815X_B2_INT_REQ_1__IR_TOUCH_STATUS__POS     (3)
#define PAH_815X_B2_INT_REQ_1__CAP_TOUCH_DETECT__POS    (4)
#define PAH_815X_B2_INT_REQ_1__CAP_NOTOUCH_DETECT__POS  (5)
#define PAH_815X_B2_INT_REQ_1__CAP_TOUCH_STATUS__POS    (6)
#define PAH_815X_B2_INT_REQ_1__HAS_INT_REQ_2__POS       (7)

#define PAH_815X_B2_INT_REQ_2__ADDR                     PAH_815X_REG_B2_INT_REQ_2
#define PAH_815X_B2_INT_REQ_2__POS                      (0)
#define PAH_815X_B2_INT_REQ_2__LEN                      (5)
#define PAH_815X_B2_INT_REQ_2__MSK                      (0x1F)
#define PAH_815X_B2_INT_REQ_2__PPG_FIFO_OVERFLOW__POS   (0)
#define PAH_815X_B2_INT_REQ_2__IR_FIFO_OVERFLOW__POS    (1)
#define PAH_815X_B2_INT_REQ_2__CAP_FIFO_OVERFLOW__POS   (2)
#define PAH_815X_B2_INT_REQ_1__IR_DATA_READY__POS       (3)
#define PAH_815X_B2_INT_REQ_1__CAP_DATA_READY__POS      (4)

#define PAH_815X_B2_FIFO_CS__ADDR               PAH_815X_REG_B2_FIFO_CS
#define PAH_815X_B2_FIFO_CS__DISABLE            (0x0F)
#define PAH_815X_B2_FIFO_CS__ENABLE_PPG         (0x0E)
#define PAH_815X_B2_FIFO_CS__ENABLE_IR          (0x0D)
#define PAH_815X_B2_FIFO_CS__ENABLE_CAP         (0x0B)
#define PAH_815X_B2_FIFO_CS__ENABLE_CAP_RAW     (0x07)

#define PAH_815X_B2_MANUAL_CLK__ADDR            PAH_815X_REG_B2_MANUAL_CLK
#define PAH_815X_B2_MANUAL_CLK__ENABLE          (0x03)
#define PAH_815X_B2_MANUAL_CLK__DISABLE         (0x04)

#define PAH_815X_B2_PPG_REPORT_NUM__ADDR        PAH_815X_REG_B2_PPG_REPORT_NUM_L
#define PAH_815X_B2_PPG_REPORT_NUM__SIZE        (2)
#define PAH_815X_B2_PPG_REPORT_NUM__L__ADDR     PAH_815X_REG_B2_PPG_REPORT_NUM_L
#define PAH_815X_B2_PPG_REPORT_NUM__L__POS      (0)
#define PAH_815X_B2_PPG_REPORT_NUM__L__LEN      (8)
#define PAH_815X_B2_PPG_REPORT_NUM__L__MSK      (0xFF)
#define PAH_815X_B2_PPG_REPORT_NUM__H__ADDR     PAH_815X_REG_B2_PPG_REPORT_NUM_H
#define PAH_815X_B2_PPG_REPORT_NUM__H__POS      (0)
#define PAH_815X_B2_PPG_REPORT_NUM__H__LEN      (2)
#define PAH_815X_B2_PPG_REPORT_NUM__H__MSK      (0x03)

#define PAH_815X_B2_PPG_FIFO_NUM__ADDR          PAH_815X_REG_B2_PPG_FIFO_NUM
#define PAH_815X_B2_PPG_FIFO_NUM__SIZE          (2)

#define PAH_815X_B2_LED_A_CTRL__ADDR            PAH_815X_REG_B2_LED_A
#define PAH_815X_B2_LED_A_CTRL__POS             (0)
#define PAH_815X_B2_LED_A_CTRL__LEN             (4)
#define PAH_815X_B2_LED_A_CTRL__MSK             (0x0F)

#define PAH_815X_B2_CH_A_MAX_EXPOTIME_1__ADDR       PAH_815X_REG_B2_CH_A_MAX_EXPOTIME_1
#define PAH_815X_B2_CH_A_MAX_EXPOTIME_1__DEFAULT    (0x00)

#define PAH_815X_B2_CH_A_MAX_EXPOTIME_2__ADDR       PAH_815X_REG_B2_CH_A_MAX_EXPOTIME_2
#define PAH_815X_B2_CH_A_MAX_EXPOTIME_2__DEFAULT    (0x02)

#define PAH_815X_B2_LED_DAC_MAX_A__ADDR         PAH_815X_REG_B2_LED_DAC_MAX_A
#define PAH_815X_B2_LED_DAC_MAX_A__DEFAULT      (0x3F)

#define PAH_815X_B2_CH_A_AE__ADDR               PAH_815X_REG_B2_CH_A_AE
#define PAH_815X_B2_CH_A_AE__DEFAULT            (0x03)

#define PAH_815X_B2_CH_A__ADDR                  PAH_815X_REG_B2_CH_A
#define PAH_815X_B2_CH_A_ENABLE__ADDR           PAH_815X_REG_B2_CH_A
#define PAH_815X_B2_CH_A_ENABLE__POS            PAH_815X_CH_X_ENABLE__POS
#define PAH_815X_B2_CH_A_ENABLE__LEN            PAH_815X_CH_X_ENABLE__LEN
#define PAH_815X_B2_CH_A_ENABLE__MSK            PAH_815X_CH_X_ENABLE__MSK
#define PAH_815X_B2_CH_A_FIFO_WRITE__ADDR       PAH_815X_REG_B2_CH_A
#define PAH_815X_B2_CH_A_FIFO_WRITE__POS        PAH_815X_CH_X_FIFO_WRITE__POS
#define PAH_815X_B2_CH_A_FIFO_WRITE__LEN        PAH_815X_CH_X_FIFO_WRITE__LEN
#define PAH_815X_B2_CH_A_FIFO_WRITE__MSK        PAH_815X_CH_X_FIFO_WRITE__MSK

#define PAH_815X_B2_CH_B_MAX_EXPOTIME_1__ADDR       PAH_815X_REG_B2_CH_B_MAX_EXPOTIME_1
#define PAH_815X_B2_CH_B_MAX_EXPOTIME_1__DEFAULT    (0x19)

#define PAH_815X_B2_CH_B_MAX_EXPOTIME_2__ADDR       PAH_815X_REG_B2_CH_B_MAX_EXPOTIME_2
#define PAH_815X_B2_CH_B_MAX_EXPOTIME_2__DEFAULT    (0x00)

#define PAH_815X_B2_LED_DAC_MAX_B__ADDR         PAH_815X_REG_B2_LED_DAC_MAX_B
#define PAH_815X_B2_LED_DAC_MAX_B__DEFAULT      (0x7F)

#define PAH_815X_B2_LED_B_CTRL__ADDR            PAH_815X_REG_B2_LED_B
#define PAH_815X_B2_LED_B_CTRL__POS             (0)
#define PAH_815X_B2_LED_B_CTRL__LEN             (4)
#define PAH_815X_B2_LED_B_CTRL__MSK             (0x0F)

#define PAH_815X_B2_CH_B_AE__ADDR               PAH_815X_REG_B2_CH_B_AE
#define PAH_815X_B2_CH_B_AE__DEFAULT            (0x03)

#define PAH_815X_B2_CH_B__ADDR                  PAH_815X_REG_B2_CH_B
#define PAH_815X_B2_CH_B_ENABLE__ADDR           PAH_815X_REG_B2_CH_B
#define PAH_815X_B2_CH_B_ENABLE__POS            PAH_815X_CH_X_ENABLE__POS
#define PAH_815X_B2_CH_B_ENABLE__LEN            PAH_815X_CH_X_ENABLE__LEN
#define PAH_815X_B2_CH_B_ENABLE__MSK            PAH_815X_CH_X_ENABLE__MSK
#define PAH_815X_B2_CH_B_FIFO_WRITE__ADDR       PAH_815X_REG_B2_CH_B
#define PAH_815X_B2_CH_B_FIFO_WRITE__POS        PAH_815X_CH_X_FIFO_WRITE__POS
#define PAH_815X_B2_CH_B_FIFO_WRITE__LEN        PAH_815X_CH_X_FIFO_WRITE__LEN
#define PAH_815X_B2_CH_B_FIFO_WRITE__MSK        PAH_815X_CH_X_FIFO_WRITE__MSK

#define PAH_815X_B2_CH_C_MAX_EXPOTIME_1__ADDR       PAH_815X_REG_B2_CH_C_MAX_EXPOTIME_1
#define PAH_815X_B2_CH_C_MAX_EXPOTIME_1__DEFAULT    (0x19)

#define PAH_815X_B2_CH_C_MAX_EXPOTIME_2__ADDR       PAH_815X_REG_B2_CH_C_MAX_EXPOTIME_2
#define PAH_815X_B2_CH_C_MAX_EXPOTIME_2__DEFAULT    (0x00)

#define PAH_815X_B2_LED_DAC_MAX_C__ADDR         PAH_815X_REG_B2_LED_DAC_MAX_C
#define PAH_815X_B2_LED_DAC_MAX_C__DEFAULT      (0x7F)

#define PAH_815X_B2_LED_C_CTRL__ADDR            PAH_815X_REG_B2_LED_C
#define PAH_815X_B2_LED_C_CTRL__POS             (0)
#define PAH_815X_B2_LED_C_CTRL__LEN             (4)
#define PAH_815X_B2_LED_C_CTRL__MSK             (0x0F)

#define PAH_815X_B2_CH_C_AE__ADDR               PAH_815X_REG_B2_CH_C_AE
#define PAH_815X_B2_CH_C_AE__DEFAULT            (0x03)

#define PAH_815X_B2_CH_C__ADDR                  PAH_815X_REG_B2_CH_C
#define PAH_815X_B2_CH_C_ENABLE__ADDR           PAH_815X_REG_B2_CH_C
#define PAH_815X_B2_CH_C_ENABLE__POS            PAH_815X_CH_X_ENABLE__POS
#define PAH_815X_B2_CH_C_ENABLE__LEN            PAH_815X_CH_X_ENABLE__LEN
#define PAH_815X_B2_CH_C_ENABLE__MSK            PAH_815X_CH_X_ENABLE__MSK
#define PAH_815X_B2_CH_C_FIFO_WRITE__ADDR       PAH_815X_REG_B2_CH_C
#define PAH_815X_B2_CH_C_FIFO_WRITE__POS        PAH_815X_CH_X_FIFO_WRITE__POS
#define PAH_815X_B2_CH_C_FIFO_WRITE__LEN        PAH_815X_CH_X_FIFO_WRITE__LEN
#define PAH_815X_B2_CH_C_FIFO_WRITE__MSK        PAH_815X_CH_X_FIFO_WRITE__MSK

#define PAH_815X_B2_CH_T_LEDDAC__ADDR           PAH_815X_REG_B2_CH_T_LEDDAC

#define PAH_815X_B2_CH_T_RPT_DIVIDER__ADDR      PAH_815X_REG_B2_CH_T_RPT_DIVIDER
#define PAH_815X_B2_CH_T_RPT_DIVIDER__SIZE      (2)

#define PAH_815X_B2_PPG_FIFO_DATA__ADDR         PAH_815X_REG_B2_PPG_FIFO_DATA

#define PAH_815X_B2_RPT_DIVIDER__ADDR           PAH_815X_REG_B2_RPT_DIVIDER_L
#define PAH_815X_B2_RPT_DIVIDER__SIZE           (2)
#define PAH_815X_B2_RPT_DIVIDER__DEFAULT        (1600)
#define PAH_815X_B2_RPT_DIVIDER__MAGIC_NUM      (32000)
#define PAH_815X_B2_RPT_DIVIDER__L__ADDR        PAH_815X_REG_B2_RPT_DIVIDER_L
#define PAH_815X_B2_RPT_DIVIDER__L__POS         (0)
#define PAH_815X_B2_RPT_DIVIDER__L__LEN         (8)
#define PAH_815X_B2_RPT_DIVIDER__L__MSK         (0xFF)
#define PAH_815X_B2_RPT_DIVIDER__H__ADDR        PAH_815X_REG_B2_RPT_DIVIDER_H
#define PAH_815X_B2_RPT_DIVIDER__H__POS         (0)
#define PAH_815X_B2_RPT_DIVIDER__H__LEN         (5)
#define PAH_815X_B2_RPT_DIVIDER__H__MSK         (0x1F)

#define PAH_815X_B2_RPTTIMER_ENABLE__ADDR       PAH_815X_REG_B2_RPTTIMER_ENABLE
#define PAH_815X_B2_RPTTIMER_ENABLE__VALUE      (0x01)
#define PAH_815X_B2_RPTTIMER_ENABLE__MIN        (160)   /* 200Hz */

#define PAH_815X_B2_UPDATE_FLAG__ADDR           PAH_815X_REG_B2_UPDATE_FLAG
#define PAH_815X_B2_UPDATE_FLAG__VALUE          (0x01)

/* Bank 4 */
#define PAH_815X_B4_CAP_SOFT_RESET__ADDR        PAH_815X_REG_B4_CAP_SOFT_RESET
#define PAH_815X_B4_CAP_SOFT_RESET__CLEAR       (0x00)
#define PAH_815X_B4_CAP_SOFT_RESET__RESET       (0x01)

#define PAH_815X_B4_GLOBAL_RESET__ADDR          PAH_815X_REG_B4_GLOBAL_RESET
#define PAH_815X_B4_GLOBAL_RESET__VALUE         (0x00)

#define PAH_815X_B4_POWERDN_MODE__ADDR          PAH_815X_REG_B4_POWERDN_MODE
#define PAH_815X_B4_POWERDN_MODE__POWER_UP      (0x00)
#define PAH_815X_B4_POWERDN_MODE__POWER_DOWN    (0x01)

/* Bank 7 */
#define PAH_815X_B7_DRIVES_NUM__ADDR            PAH_815X_REG_B7_NUM_DRIVES
#define PAH_815X_B7_DRIVES_NUM__POS             (0)
#define PAH_815X_B7_DRIVES_NUM__LEN             (2)
#define PAH_815X_B7_DRIVES_NUM__MSK             (0x03)
#define PAH_815X_B7_DRIVES_NUM__PLUS            (1)

/* Bank 9 */
#define PAH_815X_B9_LLOB_MODE__ADDR             PAH_815X_REG_B9_LLOB_MODE
#define PAH_815X_B9_LLOB_MODE__DELTA            (0x01)
#define PAH_815X_B9_LLOB_MODE__REFERENCE        (0x02)

#define PAH_815X_B9_CAP_TOUCH_THRESHOLD__ADDR       PAH_815X_REG_B9_CAP_TOUCH_TH_L
#define PAH_815X_B9_CAP_TOUCH_THRESHOLD__LEN        (2)
#define PAH_815X_B9_CAP_TOUCH_THRESHOLD__L__ADDR    PAH_815X_REG_B9_CAP_TOUCH_TH_L
#define PAH_815X_B9_CAP_TOUCH_THRESHOLD__H__ADDR    PAH_815X_REG_B9_CAP_TOUCH_TH_H

#define PAH_815X_B9_CAP_NOTOUCH_THRESHOLD__ADDR     PAH_815X_REG_B9_CAP_NOTOUCH_TH_L
#define PAH_815X_B9_CAP_NOTOUCH_THRESHOLD__LEN      (2)
#define PAH_815X_B9_CAP_NOTOUCH_THRESHOLD__L__ADDR  PAH_815X_REG_B9_CAP_NOTOUCH_TH_L
#define PAH_815X_B9_CAP_NOTOUCH_THRESHOLD__H__ADDR  PAH_815X_REG_B9_CAP_NOTOUCH_TH_H
