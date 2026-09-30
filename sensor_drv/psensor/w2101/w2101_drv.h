#ifndef __W2101_DRIVER__H
#define __W2101_DRIVER__H

#include "sensor.h"

#ifdef __cplusplus
extern "C" {
#endif  /* __cplusplus */

extern SensorDevice w2101_psensor;

typedef struct stkw2101_register_table {
    uint8_t address;
    uint8_t value;
} stkw2101_register_table;

#define W2101_FORWARD_SLAVE_ADDR         0x58

//register address
#define W2101_REG_STATE            0x00
#define W2101_REG_WAIT_H           0x02
#define W2101_REG_WAIT_L           0x03
#define W2101_REG_PRST             0x04
#define W2101_REG_IT               0x05
#define W2101_REG_SEG              0x07
#define W2101_REG_IT_CAP           0x09
#define W2101_REG_GAIN             0x0A
#define W2101_REG_IRDR             0x0B
#define W2101_REG_CALC1            0x10
#define W2101_REG_CALC2            0x11
#define W2101_REG_CALC3            0x12
#define W2101_REG_INTCFG1          0x13
#define W2101_REG_INTCFG2          0x15
#define W2101_REG_INTFLG           0x16
#define W2101_REG_THDH1            0x17
#define W2101_REG_THDH2            0x18
#define W2101_REG_THDL1            0x19
#define W2101_REG_THDL2            0x1A
#define W2101_REG_CHIPID           0x3E
#define W2101_REG_OFSH             0x5E
#define W2101_REG_OFSL             0x5F
#define W2101_REG_DATAH            0x60
#define W2101_REG_DATAL            0x61
#define W2101_REG_SWRST            0x80
#define W2101_REG_I2C_WDT          0x81

/*W2101_STATE_VALUE*/
#define W2101_EN_PS                     0x01
#define W2101_DIS_PD                    0x00
#define W2101_NEAR_PD                   0x10
#define W2101_FAR_PD                    0x20
#define W2101_BOTH_PD                   0x30

/*W2101_IT_VALUE*/
#define W2101_IT_3US                  0x01
#define W2101_IT_6US                  0x02
#define W2101_IT_12US                 0x04
#define W2101_IT_24US                 0x08

/*W2101_REG_SEG VALUE*/
#define W2101_SEG_PSMODE_DISABLE      0x00
#define W2101_SEG_PSMODE_SEG          0x40
#define W2101_SEG_PSMODE_ALTER_SEG    0x80

/*W2101_REG_IT_CAP_VALUE*/
#define W2101_REG_IT_CAP_150TF        0x00
#define W2101_REG_IT_CAP_300TF        0x01
#define W2101_REG_IT_CAP_600TF        0x02

/*W2101_REG_CALC1 VALUE*/
#define W2101_REG_CALC1_DISABLE       0x00
#define W2101_REG_CALC1_LOCAL_AVG     0x01
#define W2101_REG_CALC1_GLOBAL_AVG    0x02

/*W2101_REG_CALC2 VALUE*/
#define W2101_REG_CALC2_LOCAL_DIV_1    0x00
#define W2101_REG_CALC2_LOCAL_DIV_2    0x01
#define W2101_REG_CALC2_LOCAL_DIV_3    0x11

#define W2101_REG_CALC2_LOCAL_DIV_4    0x02
#define W2101_REG_CALC2_LOCAL_DIV_8    0x03
#define W2101_REG_CALC2_LOCAL_DIV_16   0x04
#define W2101_REG_CALC2_LOCAL_DIV_32   0x05
#define W2101_REG_CALC2_LOCAL_DIV_64   0x06
#define W2101_REG_CALC2_LOCAL_DIV_128  0x07

#define W2101_REG_CALC2_LOCAL_SUM_1    0x00
#define W2101_REG_CALC2_LOCAL_SUM_2    0x10
#define W2101_REG_CALC2_LOCAL_SUM_4    0x20
#define W2101_REG_CALC2_LOCAL_SUM_8    0x30
#define W2101_REG_CALC2_LOCAL_SUM_16   0x40
#define W2101_REG_CALC2_LOCAL_SUM_32   0x50
#define W2101_REG_CALC2_LOCAL_SUM_64   0x60
#define W2101_REG_CALC2_LOCAL_SUM_128  0x70

/*W2101_REG_CALC3 VALUE*/
#define W2101_REG_CALC3_GLOBAL_DIV_1  0x00
#define W2101_REG_CALC3_GLOBAL_DIV_2  0x01
#define W2101_REG_CALC3_GLOBAL_DIV_4  0x02
#define W2101_REG_CALC3_GLOBAL_DIV_8  0x03

/*W2101_GAIN_VALUE, squre of 2 = 2^ W2101_GAIN_x */
#define W2101_GAIN_1X                  0x0
#define W2101_GAIN_2X                  0x1
#define W2101_GAIN_4X                  0x2
#define W2101_GAIN_8X                  0x3
#define W2101_GAIN_16X                 0x4
#define W2101_GAIN_32X                 0x5
#define W2101_GAIN_64X                 0x6
#define W2101_GAIN_128X                0x7
#define W2101_GAIN_256X                0x8
#define W2101_GAIN_512X                0x9
#define W2101_GAIN_1024X               0xA
#define W2101_GAIN_2048X               0xB

/*W2101_REG_INTCFG value*/
#define W2101_CLEAR_INTFLG             ~(0x001)

/*W2101_REG_INTCFG1 value*/
#define W2101_EN_SAI                    0x1

/*W2101_REG_INTCFG2 value*/
#define W2101_EN_PS_INT                 0x1
#define W2101_EN_PS_DR_INT              0x4
#define W2101_EN_INVALID_PS_INT         0x8
#define W2101_PS_MAPPING_INT            0x10
#define W2101_PS_MAPPING_OUT_WINDOW_INT  0x20

/* W2101_REG_SWRST ,any value*/
#define W2101_SWRST_VAL           0xB6

/* W2101_REG_WDT */
#define W2101_I2C_WDT_EN          0x01

/* REG_CHIPID */
#define W2101_ID         0x54

/*****************************************************************************
* W2101 register, end
*****************************************************************************/

#ifdef __cplusplus
}
#endif  /* __cplusplus */
#endif
