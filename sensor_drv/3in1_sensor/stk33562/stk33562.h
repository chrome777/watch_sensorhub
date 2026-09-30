#ifndef __STK33562_H__
#define __STK33562_H__

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

extern SensorDevice stk33562_sensor;

#define STK33562_FORWARD_SLAVE_ADDR         0x46

#define STK_ALS_ENABLE
#define STK_PS_ENABLE
//#define misc_dev
//#define factory_dev
#define STK_TUNE0
#define STK_PS_CALI
#define STK_ALS_CALI
//#define STK_ALS_MID_FIR
//#define STK_PS_MULTI_PERSIST
//#define STK_PERIOD_REFRESH
#define STK_ALS_SKIP
#define STK_ALS_SW_AGC
#define STK_DUMP_REG

/* Define Register Map */
#define STK3A5X_STATE_REG                   0x00
#define STK3A5X_PSCTRL_REG                  0x01
#define STK3A5X_ALSCTRL1_REG                0x02
#define STK3A5X_LEDCTRL_REG                 0x03
#define STK3A5X_INTCTRL1_REG                0x04
#define STK3A5X_WAIT_REG                    0x05
#define STK3A5X_THDH1_PS_REG                0x06
#define STK3A5X_THDH2_PS_REG                0x07
#define STK3A5X_THDL1_PS_REG                0x08
#define STK3A5X_THDL2_PS_REG                0x09
#define STK3A5X_THDH1_ALS_REG               0x0A
#define STK3A5X_THDH2_ALS_REG               0x0B
#define STK3A5X_THDL1_ALS_REG               0x0C
#define STK3A5X_THDL2_ALS_REG               0x0D
#define STK3A5X_FLAG_REG                    0x10
#define STK3A5X_DATA1_PS_REG                0x11
#define STK3A5X_DATA2_PS_REG                0x12
#define STK3A5X_DATA1_ALS_REG               0x13
#define STK3A5X_DATA2_ALS_REG               0x14
#define STK3A5X_DATA1_ALS1_REG              0x17
#define STK3A5X_DATA2_ALS1_REG              0x18
#define STK3A5X_DATA1_C_REG                 0x1B
#define STK3A5X_DATA2_C_REG                 0x1C
#define STK3A5X_DATA1_PS_OFFSET_REG         0x1D
#define STK3A5X_DATA2_PS_OFFSET_REG         0x1E
#define STK3A5X_PDT_ID_REG                  0x3E
#define STK3A5X_RSRVD_REG                   0x3F
#define STK3A5X_GAINCTRL_REG                0x4E
#define STK3A5X_SW_RESET_REG                0x80
#define STK3A5X_SW_PDCTRL_REG               0xA1
#define STK3A5X_SW_INTCTRL2_REG             0xA5
#define STK3A5X_AGCTRL_REG                  0xDB

/* Define state reg */

#define STK3A5X_STATE_EN_CT_AUTOK_SHIFT        4
#define STK3A5X_STATE_EN_INTELL_PRST_SHIFT     3
#define STK3A5X_STATE_EN_WAIT_SHIFT            2
#define STK3A5X_STATE_EN_ALS_SHIFT             1
#define STK3A5X_STATE_EN_PS_SHIFT              0

#define STK3A5X_STATE_EN_CT_AUTOK_MASK         0x10
#define STK3A5X_STATE_EN_INTELL_PRST_MASK      0x08
#define STK3A5X_STATE_EN_IRO_MASK              0x10
#define STK3A5X_STATE_EN_WAIT_MASK             0x04
#define STK3A5X_STATE_EN_ALS_MASK              0x02
#define STK3A5X_STATE_EN_PS_MASK               0x01

/* Define PS ctrl reg */
#define STK3A5X_PS_PRS_SHIFT            6
#define STK3A5X_PS_GAIN_SHIFT           4
#define STK3A5X_PS_IT_SHIFT             0

#define STK3A5X_PS_PRS_MASK             0xC0
#define STK3A5X_PS_GAIN_MASK            0x30
#define STK3A5X_PS_IT_MASK              0x0F

/* Define ALS ctrl reg */
#define STK3A5X_ALS_PRS_SHIFT           6
#define STK3A5X_ALS_GAIN_SHIFT          4
#define STK3A5X_ALS_IT_SHIFT            0

#define STK3A5X_ALS_PRS_MASK            0xC0
#define STK3A5X_ALS_GAIN_MASK           0x30
#define STK3A5X_ALS_IT_MASK             0x0F

/* Define LED ctrl reg */
#define STK3A5X_EN_CTIR_SHIFT           0
#define STK3A5X_EN_CTIRFC_SHIFT         1
#define STK3A5X_LED_IRDR_SHIFT          6
#define STK3A5X_EN_CTIR_MASK            0x01
#define STK3A5X_EN_CTIRFC_MASK          0x02
#define STK3A5X_LED_IRDR_MASK           0xC0

/* Define interrupt reg */
#define STK3A5X_INT_CTRL_SHIFT          7
#define STK3A5X_INT_INVALID_PS_SHIFT    5
#define STK3A5X_INT_ALS_SHIFT           3
#define STK3A5X_INT_PS_SHIFT            0
#define STK3A5X_INT_CTRL_MASK           0x80
#define STK3A5X_INT_INVALID_PS_MASK     0x20
#define STK3A5X_INT_ALS_MASK            0x08
#define STK3A5X_INT_PS_MASK             0x07
#define STK3A5X_INT_ALS                 0x08
#define STK3A5X_INT_PS                  0x01

/* Define flag reg */
#define STK3A5X_FLG_ALSDR_SHIFT         7
#define STK3A5X_FLG_PSDR_SHIFT          6
#define STK3A5X_FLG_ALSINT_SHIFT        5
#define STK3A5X_FLG_PSINT_SHIFT         4
#define STK3A5X_FLG_OUI_SHIFT           2
#define STK3A5X_FLG_IR_RDY_SHIFT        1
#define STK3A5X_FLG_NF_SHIFT            0

#define STK3A5X_FLG_ALSDR_MASK          0x80
#define STK3A5X_FLG_PSDR_MASK           0x40
#define STK3A5X_FLG_ALSINT_MASK         0x20
#define STK3A5X_FLG_PSINT_MASK          0x10
#define STK3A5X_FLG_OUI_MASK            0x04
#define STK3A5X_FLG_IR_RDY_MASK         0x02
#define STK3A5X_FLG_NF_MASK             0x01

/* Define ALS CTRL-2 reg */
#define STK3A5X_ALSC_GAIN_SHIFT         0x04
#define STK3A5X_ALSC_GAIN_MASK          0x30

/* Define INT-2 reg */
#define STK3A5X_INT_ALS_DR_SHIFT        0x01
#define STK3A5X_INT_PS_DR_SHIFT         0x00
#define STK3A5X_INT_ALS_DR_MASK         0x02
#define STK3A5X_INT_PS_DR_MASK          0x01

/* Define ALS/PS parameters */
#define STK3A5X_PS_PRS1                0x00
#define STK3A5X_PS_PRS2                0x40
#define STK3A5X_PS_PRS4                0x80
#define STK3A5X_PS_PRS16               0xC0

#define STK3A5X_PS_GAIN1               0x00
#define STK3A5X_PS_GAIN2               0x10
#define STK3A5X_PS_GAIN4               0x20
#define STK3A5X_PS_GAIN8               0x30
#define STK3A5X_PS_GAIN16              0x01

#define STK3A5X_PS_IT100               0x00
#define STK3A5X_PS_IT200               0x01
#define STK3A5X_PS_IT400               0x02
#define STK3A5X_PS_IT800               0x03

#define STK3A5X_ALS_PRS1               0x00
#define STK3A5X_ALS_PRS2               0x40
#define STK3A5X_ALS_PRS4               0x80
#define STK3A5X_ALS_PRS8               0xC0

#define STK3A5X_ALS_GAIN1              0x00
#define STK3A5X_ALS_GAIN4              0x10
#define STK3A5X_ALS_GAIN16             0x20
#define STK3A5X_ALS_GAIN64             0x30
#define STK3A5X_ALS_GAIN128            0x02

#define STK3A5X_ALS_IT25               0x00
#define STK3A5X_ALS_IT50               0x01
#define STK3A5X_ALS_IT100              0x02
#define STK3A5X_ALS_IT200              0x03

#define STK3A5X_ALSC_GAIN1             0x00
#define STK3A5X_ALSC_GAIN4             0x10
#define STK3A5X_ALSC_GAIN16            0x20
#define STK3A5X_ALSC_GAIN64            0x30
#define STK3A5X_ALSC_GAIN128           0x04

#define STK3A5X_ALS_A_GAIN4            0x00
#define STK3A5X_ALS_A_GAIN2            0x04
#define STK3A5X_ALS_A_GAIN1            0x08

#define STK3A5X_ALSC_A_GAIN4           0x00
#define STK3A5X_ALSC_A_GAIN2           0x10
#define STK3A5X_ALSC_A_GAIN1           0x20

#define STK3A5X_LED_3_125mA            0x00
#define STK3A5X_LED_6_25mA             0x10
#define STK3A5X_LED_12_5mA             0x20
#define STK3A5X_LED_25mA               0x30
#define STK3A5X_LED_50mA               0x40
#define STK3A5X_LED_100mA              0x60
#define STK3A5X_LED_150mA              0x80

#define STK3A5X_WAIT20                 0x0C
#define STK3A5X_WAIT50                 0x20
#define STK3A5X_WAIT100                0x40

#define STK3A5X_INTELL_20              0x32
#define STK3A5X_BGIR_PS_INVALID        0x28
#define STK_PS_CALI_DATA_NUM           3
#define STK3A5X_PS_BGIR_THRESHOLD      0x64

#define STK3A5X_DEFAULT_CT             6000
#define STK3A5X_MAX_MIN_DIFF           200
#define STK3A5X_LT_N_CT                1700
#define STK3A5X_HT_N_CT                2200
#define STK3A5X_PS_BOOT_THD_RATIO      2
#define STK3A5X_PS_SMUDGE_RATIO        3

#ifdef STK_ALS_SW_AGC
    #define STK3A5X_SW_AGC_ALS_IT_HTD   30000
    #define STK3A5X_SW_AGC_ALS_IT_LTD   500
#endif

#ifdef STK_TUNE0
    #define STK3A5X_SMUDGE_DIFF             300
    #define STK3A5X_SMUDGE_NT               300
    #define STK3A5X_SMUDGE_FT               250
    #define STK3A5X_TRACKING_QUANTI         4
    #define STK3A5X_QUANTI_RANGE            10
    #define STK3A5X_BOOT_CALI_ERROR_TIMES   2
    #define STK3A5X_TUNE0_TIME              100//ms
#endif  /* #ifdef STK_TUNE0 */

#define STK3A5X_ALS_THRESHOLD           10
#define STK3A5X_CALI_FILE               "/data/misc/sensor/stkalpscali.conf"
#define STK3A5X_ALS_CALI_TARGET_LUX     500
#define STK3A5X_PS_CALI_TIMES           5
#define STK3A5X_PS_CALI_MAX_CROSSTALK   3000
#define STK3A5X_PS_CALI_DIFF            40
#define STK_CHANNEL_NUMBER              3
#define STK_CHANNEL_OFFSET              3
#define STK_CHANNEL_GOLDEN              10

#define STK3A5X_WATCH_DOG_LIMIT         10

typedef enum {
    STK3A5X_NONE    = 0x0,
    STK3A5X_ALS     = 0x1,
    STK3A5X_PS      = 0x2,
    STK3A5X_ALL     = 0x4,
} stk3a5x_sensor_type;

typedef enum {
#ifdef STK_TUNE0
    STK3A5X_TUNE0_TIMER,
#endif
    STK3A5X_DATA_TIMER_ALPS,
    STK3A5X_BOOT_REPORT_TIMER_PS,
#ifdef STK_ALS_SKIP
    STK3A5X_SKIP_TIMER_ALS,
#endif
} stk3a5x_timer_type;

typedef enum {
    STK3A5X_CALI_TIMER_ALS,
    STK3A5X_CALI_TIMER_PS,
} stk3a5x_cali_timer_type;

typedef struct stk3a5x_register_table {
    uint8_t address;
    uint8_t value;
    //uint8_t mask_bit;
} stk3a5x_register_table;

typedef enum {
    STK3A5X_PRX_NEAR_BY         = 0,
    STK3A5X_PRX_FAR_AWAY        = 1,
    STK3A5X_PRX_NEAR_BY_UNKNOWN = -1,
} stk3a5x_prx_nearby_type;

#if (defined(STK_ALS_CALI) | defined(STK_PS_CALI))
typedef enum {
    STK3A5X_CALI_IDLE,
    STK3A5X_CALI_RUNNING,
    STK3A5X_CALI_FAILED,
    STK3A5X_CALI_DONE
} stk3a5x_calibration_status;
#endif

typedef struct stk3a5x_cali_table {
    uint32_t als_version;
    uint32_t ps_version;
    uint32_t als_scale;
    uint32_t als_bias;
    uint32_t ps_near_thd;
    uint32_t ps_far_thd;
    uint32_t ps_ctir;
} stk3a5x_cali_table;

typedef struct stk3a5x_cali_info {
#if (defined(STK_ALS_CALI) | defined(STK_PS_CALI))
    stk3a5x_cali_timer_type cali_sensor;
    stk3a5x_calibration_status cali_status;
#endif
    stk3a5x_cali_table cali_para;
} stk3a5x_cali_info;

typedef enum {
    STK3A5X_ALS_DX1     = 1,
    STK3A5X_ALS_DX4     = 4,
    STK3A5X_ALS_DX16    = 16,
    STK3A5X_ALS_DX64    = 64,
    STK3A5X_ALS_DX128   = 128,
} stk3a5x_als_dgain;

typedef enum {
    STK3A5X_ALS_AX4 = 4,
    STK3A5X_ALS_AX2 = 2,
    STK3A5X_ALS_AX1 = 1,
} stk3a5x_als_again;

#ifdef __cplusplus
}
#endif
#endif
