#ifndef ALSDEMO_H
#define ALSDEMO_H

#include "sensor.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif  /* __cplusplus */
#endif  /* __cplusplus */

extern SensorDevice stk31860_als_sensor;
#define STK31860_FORWARD_SLAVE_ADDR         0x45

/* Define Register Map */
#define STK3D8X_REG_STATE                   0x00
#define STK3D8X_REG_ALSCTRL1                0x02
#define STK3D8X_REG_INTCTRL1                0x04
#define STK3D8X_REG_WAIT                    0x05
#define STK3D8X_REG_THDH1_ALS               0x0A
#define STK3D8X_REG_THDH2_ALS               0x0B
#define STK3D8X_REG_THDL1_ALS               0x0C
#define STK3D8X_REG_THDL2_ALS               0x0D
#define STK3D8X_REG_FLAG                    0x10
#define STK3D8X_REG_DATA1_ALS               0x13
#define STK3D8X_REG_DATA2_ALS               0x14
#define STK3D8X_REG_DATA1_UV                0x15
#define STK3D8X_REG_DATA2_UV                0x16
#define STK3D8X_REG_PDT_ID                  0x3E
#define STK3D8X_REG_RSRVD                   0x3F
#define STK3D8X_REG_GAINCTRL                0x4E
#define STK3D8X_REG_FIFOCTRL1               0x60
#define STK3D8X_REG_FIFO1_WM_LV             0x61
#define STK3D8X_REG_FIFO2_WM_LV             0x62
#define STK3D8X_REG_FIFOCTRL2               0x63
#define STK3D8X_REG_FIFOFCNT1               0x64
#define STK3D8X_REG_FIFOFCNT2               0x65
#define STK3D8X_REG_FIFO_OUT                0x66
#define STK3D8X_REG_FIFO_FLAG               0x67
#define STK3D8X_REG_ALSCTRL2                0x6F
#define STK3D8X_REG_SW_RESET                0x80
#define STK3D8X_REG_PDCTRL1                 0xA1
#define STK3D8X_REG_INTCTRL2                0xA5
#define STK3D8X_REG_FIFOCTRL3               0xFF

/* Define state reg */
#define  STK3D8X_STATE_EN_WAIT_SHIFT            2
#define  STK3D8X_STATE_EN_ALS_SHIFT             1
#define  STK3D8X_STATE_EN_WAIT_MASK             0x04
#define  STK3D8X_STATE_EN_ALS_MASK              0x02

/* Define ALS ctrl reg */
#define  STK3D8X_ALS_PRS_SHIFT           6
#define  STK3D8X_ALS_GAIN_SHIFT          4
#define  STK3D8X_ALS_IT_SHIFT            0
#define  STK3D8X_ALS_PRS_MASK            0xC0
#define  STK3D8X_ALS_GAIN_MASK           0x30
#define  STK3D8X_ALS_IT_MASK             0x0F

/* Define interrupt reg */
#define  STK3D8X_INT_ALS_SHIFT           3
#define  STK3D8X_INT_ALS_MASK            0x08
#define  STK3D8X_INT_ALS                 0x08

/* Define flag reg */
#define  STK3D8X_FLG_ALSDR_SHIFT            7
#define  STK3D8X_FLG_ALSINT_SHIFT           5
#define  STK3D8X_FLG_ALSSAT_SHIFT           2

#define  STK3D8X_FLG_ALSDR_MASK          0x80
#define  STK3D8X_FLG_ALSINT_MASK         0x20
#define  STK3D8X_FLG_ALSSAT_MASK         0x04

/* Define ALS parameters */
#define  STK3D8X_ALS_PRS1               0x00
#define  STK3D8X_ALS_PRS2               0x40
#define  STK3D8X_ALS_PRS4               0x80
#define  STK3D8X_ALS_PRS8               0xC0

#define  STK3D8X_ALS_GAIN1              0x00
#define  STK3D8X_ALS_GAIN4              0x10
#define  STK3D8X_ALS_GAIN16             0x20
#define  STK3D8X_ALS_GAIN64             0x30
#define  STK3D8X_ALS_GAIN128            0x02
#define  STK3D8X_ALS_GAIN128_MASK       0x02
#define  STK3D8X_ALS_GAIN128_SHIFT      1
#define  STK3D8X_ALS_GAIN_IR_MASK       0x30
#define  STK3D8X_ALS_GAIN128_IR_MASK    0x04

#define  STK3D8X_ALS_IT3                0x00 /* 增加更小的积分时间配置选项 */
#define  STK3D8X_ALS_IT25               0x03
#define  STK3D8X_ALS_IT50               0x04
#define  STK3D8X_ALS_IT100              0x05
#define  STK3D8X_ALS_IT200              0x06

#define  STK3D8X_ALS_IR_GAIN1           0x00
#define  STK3D8X_ALS_IR_GAIN4           0x10
#define  STK3D8X_ALS_IR_GAIN16          0x20
#define  STK3D8X_ALS_IR_GAIN64          0x30

#define  STK3D8X_WAIT20                 0x0C
#define  STK3D8X_WAIT50                 0x20
#define  STK3D8X_WAIT100                0x40

/** PID **/
#define STK318X_PID_LIST_NUM            2

/** sw reset value */
#define STK_STK3D8X_SWRESET             0x00

/** Off to idle time */
#define STK3D8X_OFF_TO_IDLE_MS          10  //ms

/** ALS threshold */
#define STK3D8X_ALS_THD_ADJ             0.05
#define STK3D8X_NUM_AXES                3
#define STK3D8X_MAX_MIN_DIFF            200
#define STK3D8X_LT_N_CT                 1700
#define STK3D8X_HT_N_CT                 2200

#define STK3D8X_ALS_DATA_READY_TIME     60
#define STK3D8X_ALS_THRESHOLD           30

#ifdef STK_ALS_CALI
    #define STK3D8X_ALS_CALI_DATA_READY_US  55000000
    #define STK3D8X_ALS_CALI_TARGET_LUX     500.0
#endif

#define  STK3D8X_IT_ALS_SEL_MASK            0x80
#define  STK3D8X_IT2_ALS_MASK               0x1F
#define  STK3D8X_ALS_IT192                  0x00
#define  STK3D8X_ALS_IT288                  0x01
#define  STK3D8X_ALS_IT384                  0x02
#define  STK3D8X_ALS_IT480                  0x03
#define  STK3D8X_ALS_IT576                  0x04
#define  STK3D8X_ALS_IT672                  0x05
#define  STK3D8X_ALS_IT768                  0x06
#define  STK3D8X_ALS_IT1056                 0x09
#define  STK3D8X_ALS_IT1152                 0x0A
#define  STK3D8X_ALS_IT1248                 0x0B
#define  STK3D8X_ALS_IT1344                 0x0C
#define  STK3D8X_ALS_IT1440                 0x0D
#define  STK3D8X_ALS_IT1536                 0x0E
#define  STK3D8X_ALS_IT2112                 0x14

#ifdef STK_SW_AGC
    #define STK3D8X_SW_AGC_H_THD                88
    #define STK3D8X_SW_AGC_L_THD                12
    #define STK3D8X_SW_AGC_DATA_BLOCK           128
    #define STK3D8X_SW_AGC_SAT_GOLDEN           172
    #define STK3D8X_SW_AGC_SAT_STEP             86
    #define STK3D8X_SW_AGC_ALS_IT_HTD           50000
    #define STK3D8X_SW_AGC_ALS_IT_LTD           10000
    #ifdef STK_FIFO_ENABLE
        #define STK3D8X_SW_AGC_AG_LOCK          false
    #else
        #define STK3D8X_SW_AGC_AG_LOCK          true
    #endif
#endif

typedef struct stk31860_register_table {
    uint8_t address;
    uint8_t value;
    uint8_t mask_bit;
} stk31860_register_table;


#ifdef __cplusplus
#if __cplusplus
}
#endif  /* __cplusplus */
#endif  /* __cplusplus */

#endif
